"""MoveIt planning for the shared arm commands."""

import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient

from arm_control.arm_kinematics import forward_kinematics, rpy_from_rotation
from arm_control.joint_conventions import JOINT_NAMES, interpolate_positions


MOVEIT_JOINT_NAMES = (
    'joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
    'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6',
)
PLANNING_ATTEMPTS = 3
RETRYABLE_PLANNING_ERRORS = {-1, -6, -31}


class MoveItActionError(RuntimeError):
    def __init__(self, stage, code):
        self.stage = stage
        self.code = code
        message = f'MoveIt {stage} failed with error code {code}'
        if stage == 'execution':
            message += '; check the launch terminal for controller rejection or abort details'
        super().__init__(message)


def wait_for_backend(node, publisher):
    from control_msgs.action import FollowJointTrajectory

    controller = ActionClient(node, FollowJointTrajectory, '/arm_group_controller/follow_joint_trajectory')
    try:
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            simulation = publisher.get_subscription_count() > 0
            physical = controller.server_is_ready()
            if simulation and physical:
                raise RuntimeError('Both topic and MoveIt arm drivers are active; stop one before moving')
            if node.joint_positions is not None:
                if physical:
                    return 'moveit'
                if simulation:
                    return 'topic'
        raise RuntimeError('No arm driver or joint feedback found')
    finally:
        controller.destroy()


def trajectory_positions(trajectory):
    names = list(trajectory.joint_names)
    if len(names) != len(MOVEIT_JOINT_NAMES) or set(names) != set(MOVEIT_JOINT_NAMES):
        raise ValueError('MoveIt returned an unexpected set of joints')
    order = [names.index(name) for name in MOVEIT_JOINT_NAMES]
    positions = []
    last_time = -1
    for point in trajectory.points:
        timestamp = point.time_from_start.sec * 1_000_000_000 + point.time_from_start.nanosec
        if timestamp <= last_time or len(point.positions) != len(names):
            raise ValueError('MoveIt returned an invalid timed trajectory')
        ordered = [point.positions[index] for index in order]
        if not all(math.isfinite(value) for value in ordered):
            raise ValueError('MoveIt returned non-finite joint positions')
        positions.append(ordered)
        last_time = timestamp
    if len(positions) < 2 or last_time <= 0:
        raise ValueError('MoveIt returned an empty or untimed trajectory')
    return positions


def validate_tip_path(positions, start, target, tool_offset, orientation_axes=(), tolerance=0.002,
                      trajectory=None):
    if any(abs(actual - expected) > 0.05 for actual, expected in zip(positions[0], start)):
        raise ValueError('MoveIt path starts away from the measured arm position')
    start_tip = forward_kinematics(start, tool_offset)[:3, 3]
    target_tip = target[:3, 3]
    direction = target_tip - start_tip
    length_squared = float(np.dot(direction, direction))
    previous_progress = 0.0
    samples = [positions[0]]
    order = [list(trajectory.joint_names).index(name) for name in MOVEIT_JOINT_NAMES] if trajectory else None
    for index, (previous, current) in enumerate(zip(positions, positions[1:])):
        if any(abs(end - begin) > math.radians(20) for begin, end in zip(previous, current)):
            raise ValueError('MoveIt returned a discontinuous joint path')
        start_velocity = end_velocity = []
        duration = 1.0
        if trajectory is not None:
            first, second = trajectory.points[index:index + 2]
            if first.velocities and second.velocities:
                if len(first.velocities) != len(order) or len(second.velocities) != len(order):
                    raise ValueError('MoveIt returned incomplete trajectory velocities')
                start_velocity = [first.velocities[joint] for joint in order]
                end_velocity = [second.velocities[joint] for joint in order]
                if not all(math.isfinite(value) for value in start_velocity + end_velocity):
                    raise ValueError('MoveIt returned non-finite trajectory velocities')
                duration = (second.time_from_start.sec - first.time_from_start.sec +
                            (second.time_from_start.nanosec - first.time_from_start.nanosec) / 1e9)
        for fraction in (0.25, 0.5, 0.75):
            samples.append(interpolate_positions(previous, current, start_velocity, end_velocity, duration, fraction))
        samples.append(current)
    for sample in samples:
        tip = forward_kinematics(sample, tool_offset)[:3, 3]
        progress = float(np.dot(tip - start_tip, direction) / length_squared) if length_squared > 1e-12 else 0.0
        closest = start_tip + min(1.0, max(0.0, progress)) * direction
        if (np.linalg.norm(tip - closest) > tolerance or progress < previous_progress - 0.02 or
                progress < -0.02 or progress > 1.02):
            raise ValueError('MoveIt path does not follow the requested straight brush-tip path')
        previous_progress = progress
    reached = forward_kinematics(positions[-1], tool_offset)
    if np.linalg.norm(reached[:3, 3] - target_tip) > tolerance:
        raise ValueError('MoveIt path does not reach the requested brush-tip position')
    actual_angles = rpy_from_rotation(reached[:3, :3])
    target_angles = rpy_from_rotation(target[:3, :3])
    for axis in orientation_axes:
        delta = target_angles[axis] - actual_angles[axis]
        if abs(math.atan2(math.sin(delta), math.cos(delta))) > math.radians(0.5):
            raise ValueError('MoveIt path does not reach the requested tool orientation')


def stretch_trajectory(trajectory, minimum_duration):
    final = trajectory.points[-1].time_from_start
    duration = final.sec + final.nanosec / 1e9
    if duration <= 0:
        raise ValueError('MoveIt returned an untimed trajectory')
    factor = max(1.0, minimum_duration / duration)
    if factor == 1.0:
        return duration
    for point in trajectory.points:
        timestamp = round((point.time_from_start.sec * 1_000_000_000 + point.time_from_start.nanosec) * factor)
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(timestamp, 1_000_000_000)
        point.velocities = [value / factor for value in point.velocities]
        point.accelerations = [value / factor ** 2 for value in point.accelerations]
    return duration * factor


class MoveItArmClient:
    def __init__(self, node):
        from moveit_msgs.action import ExecuteTrajectory, MoveGroup
        from moveit_msgs.srv import GetCartesianPath

        self.node = node
        self.move_group_type = MoveGroup
        self.execute_type = ExecuteTrajectory
        self.cartesian_type = GetCartesianPath
        self.move_group = ActionClient(node, MoveGroup, '/move_action')
        self.execute_action = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
        self.cartesian = node.create_client(GetCartesianPath, '/compute_cartesian_path')

    def destroy(self):
        self.move_group.destroy()
        self.execute_action.destroy()
        self.node.destroy_client(self.cartesian)

    def wait_future(self, future):
        rclpy.spin_until_future_complete(self.node, future)
        if not future.done():
            raise RuntimeError('ROS shut down before MoveIt responded')
        if future.exception() is not None:
            raise RuntimeError(f'MoveIt communication failed: {future.exception()}')
        return future.result()

    def action_result(self, client, goal, stage):
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('MoveIt action server is unavailable')
        sent = client.send_goal_async(goal)
        try:
            handle = self.wait_future(sent)
        except KeyboardInterrupt:
            handle = self.wait_future(sent)
            if handle is not None and handle.accepted:
                self.wait_future(handle.cancel_goal_async())
            raise
        if handle is None or not handle.accepted:
            raise RuntimeError('MoveIt rejected the goal')
        try:
            response = self.wait_future(handle.get_result_async())
        except KeyboardInterrupt:
            self.wait_future(handle.cancel_goal_async())
            raise
        if response is None or response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code.val != 1:
            code = response.result.error_code.val if response is not None else 'no result'
            raise MoveItActionError(stage, code)
        return response.result

    def fresh_positions(self):
        feedback_count = self.node.feedback_count
        deadline = time.monotonic() + 2.0
        while rclpy.ok() and self.node.feedback_count == feedback_count and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if self.node.feedback_count == feedback_count or self.node.joint_positions is None:
            raise RuntimeError('No fresh joint feedback before planning or executing')
        return [self.node.joint_positions[name] for name in JOINT_NAMES]

    def check_start(self, start):
        current = self.fresh_positions()
        if any(abs(actual - planned) > 0.02 for actual, planned in zip(current, start)):
            raise RuntimeError('Arm moved after planning; refusing to execute the stale plan')

    def execute(self, trajectory, duration):
        positions = trajectory_positions(trajectory.joint_trajectory)
        current = self.fresh_positions()
        if any(abs(actual - planned) > 0.02 for actual, planned in zip(current, positions[0])):
            raise RuntimeError('Arm moved after planning; refusing to execute the stale plan')
        actual_duration = stretch_trajectory(trajectory.joint_trajectory, duration)
        trajectory_positions(trajectory.joint_trajectory)
        if actual_duration > duration + 0.1:
            self.node.get_logger().info(f'MoveIt requires at least {actual_duration:.1f} seconds for this move')
        goal = self.execute_type.Goal()
        goal.trajectory = trajectory
        self.action_result(self.execute_action, goal, 'execution')

    def move_joints(self, start, target, duration, speed_scale=0.5):
        from moveit_msgs.msg import Constraints, JointConstraint

        if not math.isfinite(speed_scale) or not 0 < speed_scale <= 1:
            raise ValueError('MoveIt speed scale must be greater than 0 and at most 1')
        goal = self.move_group_type.Goal()
        goal.request.group_name = 'arm_group'
        goal.request.num_planning_attempts = 1
        goal.request.allowed_planning_time = 10.0
        goal.request.max_velocity_scaling_factor = speed_scale
        goal.request.max_acceleration_scaling_factor = speed_scale
        goal.request.start_state.is_diff = True
        goal.request.start_state.joint_state.name = list(MOVEIT_JOINT_NAMES)
        goal.request.start_state.joint_state.position = list(start)
        constraints = Constraints()
        for name, angle in zip(MOVEIT_JOINT_NAMES, target):
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(angle)
            constraint.tolerance_above = 0.002
            constraint.tolerance_below = 0.002
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        goal.request.goal_constraints = [constraints]
        goal.planning_options.plan_only = True
        for attempt in range(PLANNING_ATTEMPTS):
            try:
                result = self.action_result(self.move_group, goal, 'planning')
                break
            except MoveItActionError as error:
                if error.code not in RETRYABLE_PLANNING_ERRORS or attempt + 1 == PLANNING_ATTEMPTS:
                    raise
                self.node.get_logger().warning(
                    f'{error}; retrying planning ({attempt + 2}/{PLANNING_ATTEMPTS})')
                self.check_start(start)
        positions = trajectory_positions(result.planned_trajectory.joint_trajectory)
        if any(abs(actual - expected) > 0.05 for actual, expected in zip(positions[0], start)):
            raise ValueError('MoveIt path starts away from the measured arm position')
        if any(abs(actual - expected) > 0.01 for actual, expected in zip(positions[-1], target)):
            raise ValueError('MoveIt path does not reach the requested joint angles')
        self.execute(result.planned_trajectory, duration)

    def move_cartesian(self, start, target, tool_offset, orientation_axes, waypoints, duration, speed_scale=0.5):
        from geometry_msgs.msg import Pose
        from scipy.spatial.transform import Rotation

        if not math.isfinite(speed_scale) or not 0 < speed_scale <= 1:
            raise ValueError('MoveIt speed scale must be greater than 0 and at most 1')
        if not self.cartesian.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('MoveIt Cartesian planning service is unavailable')
        request = self.cartesian_type.Request()
        request.header.frame_id = 'g_base'
        request.start_state.is_diff = True
        request.start_state.joint_state.name = list(MOVEIT_JOINT_NAMES)
        request.start_state.joint_state.position = list(start)
        request.group_name = 'arm_group'
        request.link_name = 'joint6_flange'
        request.max_step = 0.005
        request.jump_threshold = 2.0
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = speed_scale
        request.max_acceleration_scaling_factor = speed_scale
        for waypoint in waypoints[1:]:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, waypoint[:3, 3])
            quaternion = Rotation.from_matrix(waypoint[:3, :3]).as_quat()
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, quaternion)
            request.waypoints.append(pose)
        for attempt in range(PLANNING_ATTEMPTS):
            response = self.wait_future(self.cartesian.call_async(request))
            if response is not None and response.error_code.val == 1 and response.fraction >= 0.999999:
                break
            fraction = response.fraction if response is not None else 0.0
            code = response.error_code.val if response is not None else 'no result'
            if (response is None or code not in RETRYABLE_PLANNING_ERRORS | {1} or
                    attempt + 1 == PLANNING_ATTEMPTS):
                raise RuntimeError(f'MoveIt could not plan the complete Cartesian path ({fraction:.0%}, code {code})')
            self.node.get_logger().warning(
                f'Cartesian planning incomplete ({fraction:.0%}, code {code}); '
                f'retrying ({attempt + 2}/{PLANNING_ATTEMPTS})')
            self.check_start(start)
        positions = trajectory_positions(response.solution.joint_trajectory)
        validate_tip_path(positions, start, target, tool_offset, orientation_axes,
                  trajectory=response.solution.joint_trajectory)
        self.execute(response.solution, duration)
"""MoveIt FollowJointTrajectory interface for a serial-connected MyCobot 280."""

import math
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from arm_control.joint_conventions import JOINT_LIMITS, JOINT_NAMES, interpolate_positions


MOVEIT_JOINT_NAMES = (
    'joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
    'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6',
)


def segment_error(start, end, start_velocity, end_velocity, duration, lower, upper, max_velocity):
    coefficient_a = 2 * (start - end) + duration * (start_velocity + end_velocity)
    coefficient_b = 3 * (end - start) - duration * (2 * start_velocity + end_velocity)
    coefficient_c = duration * start_velocity
    velocity_samples = [0.0, 1.0]
    if abs(coefficient_a) > 1e-12:
        extremum = -coefficient_b / (3 * coefficient_a)
        if 0 < extremum < 1:
            velocity_samples.append(extremum)
    for fraction in velocity_samples:
        velocity = (3 * coefficient_a * fraction ** 2 + 2 * coefficient_b * fraction + coefficient_c) / duration
        if abs(velocity) > max_velocity + 1e-9:
            return 'interpolated velocity exceeds the limit'
    position_samples = [0.0, 1.0]
    if abs(coefficient_a) > 1e-12:
        discriminant = (2 * coefficient_b) ** 2 - 12 * coefficient_a * coefficient_c
        if discriminant >= 0:
            root = math.sqrt(discriminant)
            position_samples.extend(((-2 * coefficient_b - root) / (6 * coefficient_a),
                                     (-2 * coefficient_b + root) / (6 * coefficient_a)))
    elif abs(coefficient_b) > 1e-12:
        position_samples.append(-coefficient_c / (2 * coefficient_b))
    for fraction in position_samples:
        if 0 <= fraction <= 1:
            position = ((coefficient_a * fraction + coefficient_b) * fraction + coefficient_c) * fraction + start
            if not lower - 1e-9 <= position <= upper + 1e-9:
                return 'interpolated position exceeds the joint limit'
    return None


def validate_trajectory(trajectory, max_velocity):
    names = list(trajectory.joint_names)
    if len(names) != len(MOVEIT_JOINT_NAMES) or set(names) != set(MOVEIT_JOINT_NAMES):
        return 'Trajectory must contain each of the six MoveIt joints exactly once'
    if not trajectory.points:
        return 'Trajectory contains no points'
    if not math.isfinite(max_velocity) or max_velocity <= 0:
        return 'Maximum velocity must be positive and finite'
    previous_time = -1.0
    previous_positions = None
    previous_velocities = None
    for point in trajectory.points:
        seconds = point.time_from_start.sec + point.time_from_start.nanosec / 1e9
        if seconds < 0 or seconds <= previous_time:
            return 'Trajectory times must be nonnegative and strictly increasing'
        if len(point.positions) != len(names):
            return 'Each trajectory point must contain six positions'
        if point.velocities and (len(point.velocities) != len(names) or
                                 not all(math.isfinite(velocity) for velocity in point.velocities)):
            return 'Trajectory velocities must be finite and contain six values'
        for index, (name, position) in enumerate(zip(names, point.positions)):
            joint_name = JOINT_NAMES[MOVEIT_JOINT_NAMES.index(name)]
            lower, upper = JOINT_LIMITS[joint_name]
            if not math.isfinite(position) or not lower <= position <= upper:
                return f'Invalid position for {name}: {position}'
            if previous_positions is not None and abs(position - previous_positions[index]) > max_velocity * (seconds - previous_time):
                return f'Trajectory exceeds the velocity limit for {name}'
            if previous_positions is not None and previous_velocities and point.velocities:
                error = segment_error(previous_positions[index], position, previous_velocities[index],
                                      point.velocities[index], seconds - previous_time, lower, upper, max_velocity)
                if error:
                    return f'{name}: {error}'
        previous_time = seconds
        previous_positions = point.positions
        previous_velocities = point.velocities
    return None


class MoveItArmDriver(Node):
    def __init__(self, arm_factory=None):
        super().__init__('moveit_arm_driver')
        self.declare_parameter('port', '')
        self.declare_parameter('baud', 1000000)
        self.declare_parameter('speed', 10)
        self.declare_parameter('command_rate', 20)
        self.declare_parameter('enable_motion', False)
        self.declare_parameter('max_velocity', 0.3)
        self.declare_parameter('start_tolerance', 0.1)
        self.declare_parameter('tracking_tolerance', 0.35)
        self.declare_parameter('goal_tolerance', math.radians(2.0))
        self.declare_parameter('goal_timeout', 5.0)
        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        self.speed = self.get_parameter('speed').value
        self.command_rate = self.get_parameter('command_rate').value
        self.enable_motion = self.get_parameter('enable_motion').value
        self.max_velocity = self.get_parameter('max_velocity').value
        self.start_tolerance = self.get_parameter('start_tolerance').value
        self.tracking_tolerance = self.get_parameter('tracking_tolerance').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.goal_timeout = self.get_parameter('goal_timeout').value
        limits = (self.max_velocity, self.start_tolerance, self.tracking_tolerance,
                  self.goal_tolerance, self.goal_timeout)
        if (not port or baud <= 0 or not 1 <= self.speed <= 100 or not 1 <= self.command_rate <= 30 or
                not all(math.isfinite(value) and value > 0 for value in limits)):
            raise ValueError('Set a serial port, valid baud, speed, command rate from 1 to 30 Hz, and positive finite limits')
        if arm_factory is None:
            from pymycobot.mycobot280 import MyCobot280
            arm_factory = MyCobot280
        self.arm = arm_factory(port, baud)
        if self.enable_motion:
            try:
                if self.arm.get_fresh_mode() != 1:
                    raise RuntimeError('Set MyCobot fresh mode to 1 before enabling motion')
            except Exception:
                self.arm.close()
                raise
        self.serial_lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.shutting_down = threading.Event()
        self.active = False
        self.positions = None
        self.feedback_time = None
        self.max_feedback_duration = 0.0
        self.moveit_publisher = self.create_publisher(JointState, '/joint_states', 10)
        self.project_publisher = self.create_publisher(JointState, '/arm/joint_states', 10)
        group = ReentrantCallbackGroup()
        self.create_timer(0.1, self.read_feedback, callback_group=group)
        self.server = ActionServer(
            self, FollowJointTrajectory, '/arm_group_controller/follow_joint_trajectory',
            execute_callback=self.execute, goal_callback=self.accept_goal,
            cancel_callback=lambda request: CancelResponse.ACCEPT, callback_group=group)
        if not self.enable_motion:
            self.get_logger().warning('Read-only mode: trajectory execution is disabled')

    def read_feedback(self):
        try:
            with self.serial_lock:
                feedback_started = time.monotonic()
                angles = self.arm.get_angles()
                feedback_duration = time.monotonic() - feedback_started
            if (not isinstance(angles, (list, tuple)) or len(angles) != 6 or
                    not all(isinstance(angle, (int, float)) and math.isfinite(angle) for angle in angles)):
                raise ValueError('Invalid joint feedback')
            positions = [math.radians(angle) for angle in angles]
            with self.state_lock:
                self.positions = positions
                self.feedback_time = time.monotonic()
                self.max_feedback_duration = max(self.max_feedback_duration, feedback_duration)
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = list(MOVEIT_JOINT_NAMES)
            message.position = positions
            self.moveit_publisher.publish(message)
            message.name = list(JOINT_NAMES)
            self.project_publisher.publish(message)
        except Exception as error:
            with self.state_lock:
                self.feedback_time = None
            self.get_logger().error(f'Failed to read MyCobot feedback: {error}')

    def current_positions(self):
        with self.state_lock:
            if self.feedback_time is None or time.monotonic() - self.feedback_time > 1.0:
                return None
            return list(self.positions)

    def accept_goal(self, goal):
        error = validate_trajectory(goal.trajectory, self.max_velocity)
        if goal.multi_dof_trajectory.points:
            error = 'Multi-DOF trajectories are not supported'
        if goal.path_tolerance or goal.goal_tolerance or goal.goal_time_tolerance.sec or goal.goal_time_tolerance.nanosec:
            error = 'Custom action tolerances are not supported; configure driver tolerances instead'
        if goal.trajectory.header.stamp.sec or goal.trajectory.header.stamp.nanosec:
            error = 'Scheduled trajectory start times are not supported'
        positions = self.current_positions()
        if not self.enable_motion:
            error = 'Arm motion is disabled'
        elif positions is None:
            error = 'No recent valid joint feedback'
        if error:
            self.get_logger().warning(f'Rejecting trajectory: {error}')
            return GoalResponse.REJECT
        first = goal.trajectory.points[0]
        order = [goal.trajectory.joint_names.index(name) for name in MOVEIT_JOINT_NAMES]
        if any(abs(positions[index] - first.positions[order[index]]) > self.start_tolerance
               for index in range(6)):
            self.get_logger().warning('Rejecting trajectory: first point differs from current position')
            return GoalResponse.REJECT
        with self.state_lock:
            if self.active:
                return GoalResponse.REJECT
            self.active = True
        return GoalResponse.ACCEPT

    def stop_arm(self):
        try:
            with self.serial_lock:
                self.arm.stop()
        except Exception as error:
            self.get_logger().error(f'Failed to stop arm: {error}; use the physical emergency stop')

    def execute(self, goal_handle):
        result = FollowJointTrajectory.Result()
        trajectory = goal_handle.request.trajectory
        order = [trajectory.joint_names.index(name) for name in MOVEIT_JOINT_NAMES]
        points = [(point.time_from_start.sec + point.time_from_start.nanosec / 1e9,
                   [point.positions[index] for index in order],
                   [point.velocities[index] for index in order] if point.velocities else [])
                  for point in trajectory.points]
        started = time.monotonic()
        next_update = started
        final_command_time = None
        first_command = None
        last_command = None
        command_count = 0
        max_command_gap = 0.0
        max_serial_wait = 0.0
        max_command_duration = 0.0
        try:
            actual = self.current_positions()
            if actual is None or any(abs(actual[index] - points[0][1][index]) > self.start_tolerance
                                     for index in range(6)):
                raise RuntimeError('Arm moved away from the planned starting position')
            while rclpy.ok() and not self.shutting_down.is_set():
                if goal_handle.is_cancel_requested:
                    self.stop_arm()
                    goal_handle.canceled()
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    return result
                serial_wait_started = time.monotonic()
                with self.serial_lock:
                    max_serial_wait = max(max_serial_wait, time.monotonic() - serial_wait_started)
                    if self.shutting_down.is_set() or goal_handle.is_cancel_requested:
                        continue
                    actual = self.current_positions()
                    if actual is None:
                        raise RuntimeError('Joint feedback is unavailable or stale')
                    elapsed = time.monotonic() - started
                    previous_time, previous, previous_velocity = points[0]
                    desired = previous
                    for next_time, next_positions, next_velocity in points[1:]:
                        if elapsed < next_time:
                            fraction = max(0.0, min(1.0, (elapsed - previous_time) / (next_time - previous_time)))
                            desired = interpolate_positions(previous, next_positions, previous_velocity, next_velocity,
                                                            next_time - previous_time, fraction)
                            break
                        previous_time, previous, previous_velocity = next_time, next_positions, next_velocity
                        desired = previous
                    error = max(abs(target - measured) for target, measured in zip(desired, actual))
                    if elapsed >= points[-1][0] and final_command_time is not None:
                        with self.state_lock:
                            final_feedback = self.feedback_time
                            final_positions = list(self.positions) if self.positions is not None else None
                        if (final_feedback is not None and final_feedback > final_command_time and
                                final_positions is not None and
                                max(abs(target - measured) for target, measured in zip(points[-1][1], final_positions))
                                <= self.goal_tolerance):
                            goal_handle.succeed()
                            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                            return result
                    if error > self.tracking_tolerance:
                        raise RuntimeError('Arm exceeded tracking tolerance')
                    if elapsed > points[-1][0] + self.goal_timeout:
                        raise RuntimeError('Arm did not reach the final position')
                    command_time = time.monotonic()
                    response = self.arm.send_angles([math.degrees(position) for position in desired], self.speed)
                    max_command_duration = max(max_command_duration, time.monotonic() - command_time)
                    if first_command is None:
                        first_command = command_time
                    if last_command is not None:
                        max_command_gap = max(max_command_gap, command_time - last_command)
                    last_command = command_time
                    command_count += 1
                    if elapsed >= points[-1][0] and final_command_time is None:
                        final_command_time = time.monotonic()
                if response == -1:
                    raise RuntimeError('MyCobot did not acknowledge a motion command')
                next_update = max(next_update + 1.0 / self.command_rate, time.monotonic())
                self.shutting_down.wait(max(0.001, next_update - time.monotonic()))
            raise RuntimeError('ROS is shutting down')
        except Exception as error:
            self.stop_arm()
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            result.error_string = str(error)
            self.get_logger().error(f'Trajectory aborted: {error}')
            return result
        finally:
            if command_count > 1 and last_command > first_command:
                actual_rate = (command_count - 1) / (last_command - first_command)
                with self.state_lock:
                    max_feedback_duration = self.max_feedback_duration
                self.get_logger().info(f'Command stream: {actual_rate:.1f} Hz '
                                       f'(target {self.command_rate} Hz, max gap {max_command_gap * 1000:.0f} ms, '
                                       f'max serial wait {max_serial_wait * 1000:.0f} ms, '
                                       f'max send {max_command_duration * 1000:.0f} ms, '
                                       f'max feedback read {max_feedback_duration * 1000:.0f} ms)')
            with self.state_lock:
                self.active = False


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=3)
    try:
        node = MoveItArmDriver()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutting_down.set()
            node.stop_arm()
            executor.shutdown()
            node.server.destroy()
            node.arm.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
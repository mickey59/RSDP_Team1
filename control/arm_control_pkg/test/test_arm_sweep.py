import math
import importlib.util
import subprocess
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient, ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from arm_control.arm_kinematics import forward_kinematics, pose_error, pose_matrix, rpy_from_rotation, solve_inverse_kinematics
from arm_control.arm_joint_angles import make_target_angles
from arm_control.arm_sweep import ArmSweep, flange_waypoints, interpolate_angles, make_target_pose, parse_arguments, plan_cartesian_path, tip_position_error, validate_angles
from arm_control.joint_conventions import JOINT_NAMES
from arm_control.moveit_commands import MOVEIT_JOINT_NAMES, MoveItActionError, MoveItArmClient, stretch_trajectory, trajectory_positions, validate_tip_path
from arm_control.tool_geometry import BRUSH_HEAD_OFFSET
from sensor_msgs.msg import JointState

driver_path = Path(__file__).resolve().parents[3] / 'physical_drivers' / 'moveit_arm_driver.py'
driver_spec = importlib.util.spec_from_file_location('physical_moveit_driver', driver_path)
physical_driver = importlib.util.module_from_spec(driver_spec)
driver_spec.loader.exec_module(physical_driver)

try:
    from moveit_msgs.action import ExecuteTrajectory, MoveGroup
    from moveit_msgs.srv import GetCartesianPath
except ImportError:
    ExecuteTrajectory = MoveGroup = GetCartesianPath = None


class TestArmSweep(unittest.TestCase):
    def test_partial_target_preserves_coordinates_and_leaves_other_angles_free(self):
        current = forward_kinematics(np.radians([10, -40, 20, 15, -5, 30]), BRUSH_HEAD_OFFSET)
        arguments = parse_arguments(['--x', '0.2', '--yaw', '45'])

        target, axes = make_target_pose(current, arguments)

        self.assertAlmostEqual(target[0, 3], 0.2)
        self.assertTrue(np.allclose(target[1:3, 3], current[1:3, 3]))
        self.assertAlmostEqual(rpy_from_rotation(target[:3, :3])[2], math.radians(45))
        self.assertEqual(axes, [2])
        self.assertFalse(hasattr(arguments, 'joints'))

    def test_full_pose_with_individual_arguments(self):
        arguments = parse_arguments(['--x', '0.2', '--y', '0.1', '--z', '0.3',
                                     '--roll', '10', '--pitch', '20', '--yaw', '30'])
        target, axes = make_target_pose(np.eye(4), arguments)
        self.assertTrue(np.allclose(target[:3, 3], [0.2, 0.1, 0.3]))
        self.assertTrue(np.allclose(rpy_from_rotation(target[:3, :3]), np.radians([10, 20, 30])))
        self.assertEqual(axes, [0, 1, 2])

    def test_sweep_speed_scale_validation(self):
        self.assertEqual(parse_arguments(['--x', '0.2', '--speed-scale', '1']).speed_scale, 1.0)
        with self.assertRaises(SystemExit):
            parse_arguments(['--x', '0.2', '--speed-scale', '1.1'])

    def test_joint_angle_targets_preserve_unselected_joints(self):
        current = np.radians([10, -40, 20, 15, -5, 30])

        target = make_target_angles(current, {'arm_joint_2': -25.0, 'arm_joint_4': 5.0})

        self.assertAlmostEqual(target[1], math.radians(-25.0))
        self.assertAlmostEqual(target[3], math.radians(5.0))
        self.assertTrue(np.array_equal(np.asarray(target)[[0, 2, 4, 5]], current[[0, 2, 4, 5]]))

    def test_interpolation(self):
        start = [0, -90, 22, 25, 0, 0]
        end = [0, -68, 23, -20, 0, 0]
        self.assertEqual(interpolate_angles(start, end, 0), start)
        self.assertEqual(interpolate_angles(start, end, 0.5), [0, -79, 22.5, 2.5, 0, 0])
        self.assertEqual(interpolate_angles(start, end, 1), end)
        self.assertLess(interpolate_angles([0], [1], 0.1)[0], 0.1)
        self.assertGreater(interpolate_angles([0], [1], 0.9)[0], 0.9)

    def test_physical_interpolation_uses_waypoint_velocities(self):
        interpolate = physical_driver.interpolate_positions
        self.assertAlmostEqual(interpolate([0.0], [0.2], [0.0], [0.0], 1.0, 0.25)[0], 0.03125)
        self.assertAlmostEqual(interpolate([0.0], [0.2], [0.0], [0.0], 1.0, 1.0)[0], 0.2)
        self.assertAlmostEqual(interpolate([0.0], [0.2], [], [], 1.0, 0.25)[0], 0.05)
        before = interpolate([0.0], [0.1], [0.0], [0.1], 1.0, 0.99999)[0]
        after = interpolate([0.1], [0.2], [0.1], [0.0], 1.0, 0.00001)[0]
        self.assertAlmostEqual((0.1 - before) / 0.00001, 0.1, places=4)
        self.assertAlmostEqual((after - 0.1) / 0.00001, 0.1, places=4)

    def test_physical_trajectory_rejects_unsafe_interpolated_motion(self):
        make_point = lambda position, velocity, sec: JointTrajectoryPoint(
            positions=[position] * 6, velocities=[velocity] * 6, time_from_start=Duration(sec=sec))
        trajectory = JointTrajectory(joint_names=list(physical_driver.MOVEIT_JOINT_NAMES))
        trajectory.points = [make_point(0.0, 0.0, 0), make_point(0.2, 0.0, 1)]
        self.assertIsNone(physical_driver.validate_trajectory(trajectory, 0.3))
        trajectory.points[0].velocities = [0.3] * 6
        trajectory.points[1].velocities = [-0.3] * 6
        self.assertIsNotNone(physical_driver.validate_trajectory(trajectory, 0.3))
        trajectory.points[0].velocities = [float('nan')] * 6
        self.assertIsNotNone(physical_driver.validate_trajectory(trajectory, 0.3))

    def test_physical_trajectory_allows_safe_reversal_between_samples(self):
        trajectory = JointTrajectory(joint_names=list(physical_driver.MOVEIT_JOINT_NAMES))
        trajectory.points = [
            JointTrajectoryPoint(positions=[0.1] * 6, velocities=[-0.05] * 6),
            JointTrajectoryPoint(positions=[0.1] * 6, velocities=[0.05] * 6,
                                 time_from_start=Duration(nanosec=200_000_000)),
        ]
        self.assertIsNone(physical_driver.validate_trajectory(trajectory, 0.3))

    def test_physical_trajectory_rejects_reversal_past_joint_limit(self):
        trajectory = JointTrajectory(joint_names=list(physical_driver.MOVEIT_JOINT_NAMES))
        positions = [physical_driver.JOINT_LIMITS['arm_joint_1'][1] - 0.001] + [0.0] * 5
        trajectory.points = [
            JointTrajectoryPoint(positions=positions, velocities=[0.2] + [0.0] * 5),
            JointTrajectoryPoint(positions=positions, velocities=[-0.2] + [0.0] * 5,
                                 time_from_start=Duration(nanosec=100_000_000)),
        ]
        self.assertIn('joint limit', physical_driver.validate_trajectory(trajectory, 0.3))

    def test_cartesian_path_follows_intermediate_positions(self):
        start = np.radians([10, -40, 20, 15, -5, 30])
        current = forward_kinematics(start, BRUSH_HEAD_OFFSET)
        target = current.copy()
        target[0, 3] += 0.03

        path = plan_cartesian_path(start, target, BRUSH_HEAD_OFFSET, [])

        self.assertIsNotNone(path)
        self.assertGreater(len(path), 2)
        for index, waypoint in enumerate(path):
            expected = current[:3, 3] + (target[:3, 3] - current[:3, 3]) * index / (len(path) - 1)
            actual = forward_kinematics(waypoint, BRUSH_HEAD_OFFSET)[:3, 3]
            self.assertLess(np.linalg.norm(actual - expected), 0.001)

    def test_cartesian_path_rejects_discontinuous_solution(self):
        start = np.radians([10, -40, 20, 15, -5, 30])
        target = forward_kinematics(start, BRUSH_HEAD_OFFSET)
        target[0, 3] += 0.01
        with patch('arm_control.arm_sweep.solve_inverse_kinematics', return_value=start + math.radians(30)):
            self.assertIsNone(plan_cartesian_path(start, target, BRUSH_HEAD_OFFSET, []))

    def test_flange_waypoints_preserve_brush_tip_positions(self):
        angles = np.radians([10, -40, 20, 15, -5, 30])
        target = forward_kinematics(angles, BRUSH_HEAD_OFFSET)
        target[0, 3] += 0.02
        path = plan_cartesian_path(angles, target, BRUSH_HEAD_OFFSET, [])
        self.assertIsNotNone(path)
        for joints, flange in zip(path, flange_waypoints(path)):
            tip = flange[:3, 3] + flange[:3, :3] @ BRUSH_HEAD_OFFSET
            self.assertTrue(np.allclose(tip, forward_kinematics(joints, BRUSH_HEAD_OFFSET)[:3, 3]))

    def test_cartesian_path_rejects_unreachable_waypoint(self):
        start = np.radians([10, -40, 20, 15, -5, 30])
        target = forward_kinematics(start, BRUSH_HEAD_OFFSET)
        target[0, 3] += 0.01
        with patch('arm_control.arm_sweep.solve_inverse_kinematics', return_value=None):
            self.assertIsNone(plan_cartesian_path(start, target, BRUSH_HEAD_OFFSET, []))

    def test_invalid_angles_are_rejected(self):
        with self.assertRaises(ValueError):
            validate_angles([0, math.nan, 0, 0, 0, 0])

    def test_feedback_requires_all_joints_and_matching_positions(self):
        arm = ArmSweep.__new__(ArmSweep)
        arm.joint_positions = None
        arm.feedback_count = 0
        arm.receive_joint_states(JointState(name=list(JOINT_NAMES[:1]), position=[0.0]))
        self.assertFalse(arm.at_angles([0, 0, 0, 0, 0, 0]))
        arm.receive_joint_states(JointState(name=list(reversed(JOINT_NAMES)), position=[0.0] * 6))
        self.assertEqual(arm.feedback_count, 1)
        self.assertTrue(arm.at_angles([0, 0, 0, 0, 0, 0]))
        self.assertFalse(arm.at_angles([0, 10, 0, 0, 0, 0]))

    def test_inverse_kinematics_reaches_pose_from_nearby_seed(self):
        angles = np.radians([20, -40, 30, 25, 10, 15])
        offset = BRUSH_HEAD_OFFSET
        target = forward_kinematics(angles, offset)
        solution = solve_inverse_kinematics(target, angles + 0.2, offset)
        self.assertIsNotNone(solution)
        self.assertTrue(np.allclose(forward_kinematics(solution, offset)[:3, 3], target[:3, 3], atol=1e-3))

    def test_inverse_kinematics_keeps_unselected_joints_fixed(self):
        start = np.radians([10, -40, 20, 15, -5, 30])
        target_angles = start.copy()
        target_angles[1:4] += np.radians([8, -10, 12])
        target = forward_kinematics(target_angles, BRUSH_HEAD_OFFSET)

        solution = solve_inverse_kinematics(
            target, start, BRUSH_HEAD_OFFSET, position_only=True, movable_joints=[2, 3, 4])

        self.assertIsNotNone(solution)
        self.assertTrue(np.allclose(solution[[0, 4, 5]], start[[0, 4, 5]], atol=0))
        self.assertTrue(np.allclose(
            forward_kinematics(solution, BRUSH_HEAD_OFFSET)[:3, 3], target[:3, 3], atol=1e-3))

    def test_unreachable_pose_returns_none(self):
        target = pose_matrix([2.0, 0.0, 0.0], [0, 0, 0])
        self.assertIsNone(solve_inverse_kinematics(target, [0] * 6))

    def test_pose_error_detects_half_turn(self):
        target = pose_matrix([0, 0, 0], [math.pi, 0, 0])
        self.assertAlmostEqual(np.linalg.norm(pose_error(np.eye(4), target)[3:]), math.pi)

    def test_inverse_kinematics_constrains_only_requested_orientation_axis(self):
        start = np.radians([10, -40, 20, 15, -5, 30])
        desired = start + np.radians([5, 4, -3, 2, 4, 8])
        target = forward_kinematics(desired, BRUSH_HEAD_OFFSET)

        solution = solve_inverse_kinematics(target, start, BRUSH_HEAD_OFFSET, orientation_axes=[2])

        self.assertIsNotNone(solution)
        reached = forward_kinematics(solution, BRUSH_HEAD_OFFSET)
        self.assertTrue(np.allclose(reached[:3, 3], target[:3, 3], atol=1e-3))
        self.assertAlmostEqual(rpy_from_rotation(reached[:3, :3])[2],
                               rpy_from_rotation(target[:3, :3])[2], delta=math.radians(0.5))

    def test_tool_offset_moves_the_tip(self):
        straight = forward_kinematics([0] * 6, (0, 0, 0.1))
        flange = forward_kinematics([0] * 6)
        self.assertAlmostEqual(np.linalg.norm(straight[:3, 3] - flange[:3, 3]), 0.1)

    def test_tip_position_error_matches_reported_missed_target(self):
        target = pose_matrix([0.5, 0.0, -0.09], [0, 0, 0])
        reached = pose_matrix([0.486, 0.0, -0.111], [0, 0, 0])
        self.assertAlmostEqual(tip_position_error(reached, target), 0.0252388589)

    def test_moveit_rejects_malformed_or_off_line_trajectory(self):
        start = np.radians([10, -40, 20, 15, -5, 30])
        target = forward_kinematics(start, BRUSH_HEAD_OFFSET)
        target[0, 3] += 0.02
        path = plan_cartesian_path(start, target, BRUSH_HEAD_OFFSET, [])
        self.assertIsNotNone(path)
        trajectory = JointTrajectory(joint_names=list(reversed(MOVEIT_JOINT_NAMES)))
        trajectory.points = [JointTrajectoryPoint(
            positions=list(map(float, reversed(point))), time_from_start=Duration(sec=index))
            for index, point in enumerate(path)]
        positions = trajectory_positions(trajectory)
        validate_tip_path(positions, start, target, BRUSH_HEAD_OFFSET)
        positions[-1][1] += 0.2
        with self.assertRaises(ValueError):
            validate_tip_path(positions, start, target, BRUSH_HEAD_OFFSET)
        trajectory.points[-1].time_from_start = Duration(sec=0)
        with self.assertRaises(ValueError):
            trajectory_positions(trajectory)

    def test_moveit_checks_tip_between_velocity_interpolated_points(self):
        start = [0.0] * 6
        target = forward_kinematics(start, BRUSH_HEAD_OFFSET)
        trajectory = JointTrajectory(joint_names=list(MOVEIT_JOINT_NAMES), points=[
            JointTrajectoryPoint(positions=start, velocities=[0.2] + [0.0] * 5),
            JointTrajectoryPoint(positions=start, velocities=[-0.2] + [0.0] * 5,
                                 time_from_start=Duration(sec=1)),
        ])
        with self.assertRaisesRegex(ValueError, 'straight brush-tip path'):
            validate_tip_path(trajectory_positions(trajectory), start, target, BRUSH_HEAD_OFFSET,
                              trajectory=trajectory)

    def test_moveit_duration_only_slows_trajectory(self):
        trajectory = JointTrajectory(points=[
            JointTrajectoryPoint(time_from_start=Duration(sec=0), velocities=[2.0], accelerations=[4.0]),
            JointTrajectoryPoint(time_from_start=Duration(sec=2), velocities=[2.0], accelerations=[4.0]),
        ])
        self.assertEqual(stretch_trajectory(trajectory, 1.0), 2.0)
        self.assertEqual(stretch_trajectory(trajectory, 4.0), 4.0)
        self.assertEqual(trajectory.points[-1].time_from_start.sec, 4)
        self.assertEqual(list(trajectory.points[-1].velocities), [1.0])
        self.assertEqual(list(trajectory.points[-1].accelerations), [1.0])


class TestTopicCommands(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.start = np.radians([10, -40, 20, 15, -5, 30])
        self.angles = list(map(float, self.start))
        self.received = []
        self.server = Node('test_sim_arm_driver')
        self.server.create_subscription(JointState, '/arm/joint_commands', self.command, 10)
        self.feedback = self.server.create_publisher(JointState, '/arm/joint_states', 10)
        self.server.create_timer(0.05, self.publish_feedback)
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.server)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()

    def tearDown(self):
        self.executor.shutdown()
        self.thread.join()
        self.server.destroy_node()

    def command(self, message):
        self.received.append(message)
        self.angles = list(message.position)

    def publish_feedback(self):
        self.feedback.publish(JointState(name=list(JOINT_NAMES), position=list(self.angles)))

    def test_existing_joint_command_uses_simulation_backend(self):
        result = subprocess.run(
            [sys.executable, '-c', 'from arm_control.arm_joint_angles import main; raise SystemExit(main())',
             '--1', '11', '--duration', '0.3'], capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertTrue(self.received)
        self.assertAlmostEqual(self.angles[0], math.radians(11))
        self.assertTrue(np.allclose(self.angles[1:], self.start[1:]))

    def test_existing_sweep_command_uses_simulation_backend(self):
        target = forward_kinematics(self.start, BRUSH_HEAD_OFFSET)
        target[0, 3] += 0.02
        result = subprocess.run(
            [sys.executable, '-c', 'from arm_control.arm_sweep import main; raise SystemExit(main())',
             '--x', str(target[0, 3]), '--duration', '0.3'], capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertTrue(self.received)
        reached = forward_kinematics(self.angles, BRUSH_HEAD_OFFSET)
        self.assertTrue(np.allclose(reached[:3, 3], target[:3, 3], atol=0.001))


class TestPhysicalTrajectory(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=['--ros-args', '-p', 'port:=fake', '-p', 'enable_motion:=true'])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        class FakeArm:
            def __init__(self, port, baud):
                self.angles = [0.0] * 6
                self.commands = []
                self.stopped = False

            def get_fresh_mode(self):
                return 1

            def get_angles(self):
                return list(self.angles)

            def send_angles(self, angles, speed):
                self.angles = list(angles)
                self.commands.append(list(angles))
                return 1

            def stop(self):
                self.stopped = True

            def close(self):
                pass

        self.node = physical_driver.MoveItArmDriver(FakeArm)
        self.node.read_feedback()
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()

    def tearDown(self):
        self.executor.shutdown()
        self.thread.join()
        self.node.server.destroy()
        self.node.destroy_node()

    def test_driver_streams_smooth_targets_and_confirms_final_feedback(self):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(physical_driver.MOVEIT_JOINT_NAMES)
        goal.trajectory.points = [
            JointTrajectoryPoint(positions=[0.0] * 6, velocities=[0.0] * 6),
            JointTrajectoryPoint(positions=[0.08] + [0.0] * 5, velocities=[0.0] * 6,
                                 time_from_start=Duration(sec=1)),
        ]

        class GoalHandle:
            request = goal
            is_cancel_requested = False
            status = None

            def succeed(self):
                self.status = 'succeeded'

            def abort(self):
                self.status = 'aborted'

        handle = GoalHandle()
        result = self.node.execute(handle)
        self.assertEqual(handle.status, 'succeeded')
        self.assertEqual(result.error_code, FollowJointTrajectory.Result.SUCCESSFUL)
        self.assertEqual(self.node.command_rate, 20)
        self.assertGreaterEqual(len(self.node.arm.commands), 12)
        self.assertAlmostEqual(self.node.arm.commands[-1][0], math.degrees(0.08))
        self.assertTrue(all(first[0] <= second[0] for first, second in
                            zip(self.node.arm.commands, self.node.arm.commands[1:])))

    def test_cancel_stops_arm(self):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(physical_driver.MOVEIT_JOINT_NAMES)
        goal.trajectory.points = [JointTrajectoryPoint(positions=[0.0] * 6)]

        class GoalHandle:
            request = goal
            is_cancel_requested = True
            status = None

            def canceled(self):
                self.status = 'canceled'

        handle = GoalHandle()
        self.node.execute(handle)
        self.assertEqual(handle.status, 'canceled')
        self.assertTrue(self.node.arm.stopped)
        self.assertEqual(self.node.arm.commands, [])

    def test_serial_delay_does_not_send_a_stale_target(self):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(physical_driver.MOVEIT_JOINT_NAMES)
        goal.trajectory.points = [
            JointTrajectoryPoint(positions=[0.0] * 6),
            JointTrajectoryPoint(positions=[0.08] + [0.0] * 5, time_from_start=Duration(sec=1)),
        ]

        class GoalHandle:
            request = goal
            is_cancel_requested = False
            status = None

            def succeed(self):
                self.status = 'succeeded'

            def abort(self):
                self.status = 'aborted'

        handle = GoalHandle()
        blocked = threading.Event()

        class ObservedLock:
            def __init__(self):
                self.lock = threading.Lock()

            def __enter__(self):
                if threading.current_thread().name == 'trajectory-test-worker':
                    blocked.set()
                self.lock.acquire()

            def __exit__(self, *args):
                self.lock.release()

        self.node.serial_lock = ObservedLock()
        with self.node.serial_lock:
            worker = threading.Thread(target=self.node.execute, args=(handle,), name='trajectory-test-worker')
            worker.start()
            self.assertTrue(blocked.wait(1.0))
            threading.Event().wait(0.25)
        worker.join(timeout=3.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(handle.status, 'succeeded')
        self.assertGreater(self.node.arm.commands[0][0], math.degrees(0.08 * 0.2))

    def test_action_server_accepts_safe_reversal(self):
        client_node = Node('test_trajectory_action_client')
        client = ActionClient(client_node, FollowJointTrajectory, '/arm_group_controller/follow_joint_trajectory')
        try:
            self.assertTrue(client.wait_for_server(timeout_sec=5.0))
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = list(physical_driver.MOVEIT_JOINT_NAMES)
            goal.trajectory.points = [
                JointTrajectoryPoint(positions=[0.0] * 6, velocities=[0.05] + [0.0] * 5),
                JointTrajectoryPoint(positions=[0.0] * 6, velocities=[-0.05] + [0.0] * 5,
                                     time_from_start=Duration(nanosec=200_000_000)),
            ]
            sent = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(client_node, sent, timeout_sec=5.0)
            self.assertTrue(sent.done())
            handle = sent.result()
            self.assertTrue(handle.accepted)
            result = handle.get_result_async()
            rclpy.spin_until_future_complete(client_node, result, timeout_sec=5.0)
            self.assertTrue(result.done())
            self.assertEqual(result.result().result.error_code, FollowJointTrajectory.Result.SUCCESSFUL)
        finally:
            client.destroy()
            client_node.destroy_node()

    def test_command_rate_parameter(self):
        script = (
            'import importlib.util, rclpy, sys; '
            f'spec=importlib.util.spec_from_file_location("driver", {str(driver_path)!r}); '
            'driver=importlib.util.module_from_spec(spec); spec.loader.exec_module(driver); '
            'rclpy.init(args=["--ros-args", "-p", "port:=fake", "-p", "command_rate:="+sys.argv[1]]); '
            'node=driver.MoveItArmDriver(lambda port, baud: object()); '
            'print("rate:", node.command_rate); node.server.destroy(); node.destroy_node(); rclpy.shutdown()'
        )
        valid = subprocess.run([sys.executable, '-c', script, '10'], capture_output=True, text=True, timeout=15)
        self.assertEqual(valid.returncode, 0, valid.stdout + valid.stderr)
        self.assertIn('rate: 10', valid.stdout)
        invalid = subprocess.run([sys.executable, '-c', script, '31'], capture_output=True, text=True, timeout=15)
        self.assertNotEqual(invalid.returncode, 0)
        self.assertIn('command rate from 1 to 30 Hz', invalid.stderr)


@unittest.skipIf(MoveGroup is None, 'MoveIt messages are not installed')
class TestMoveItActions(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.start = np.radians([10, -40, 20, 15, -5, 30])
        self.target = forward_kinematics(self.start, BRUSH_HEAD_OFFSET)
        self.target[0, 3] += 0.02
        self.path = plan_cartesian_path(self.start, self.target, BRUSH_HEAD_OFFSET, [])
        self.assertIsNotNone(self.path)
        self.trajectory = JointTrajectory(joint_names=list(MOVEIT_JOINT_NAMES), points=[
            JointTrajectoryPoint(positions=list(map(float, point)), time_from_start=Duration(sec=index))
            for index, point in enumerate(self.path)])
        self.requests = []
        self.executions = []
        self.execution_error = None
        self.execution_position_offset = 0.0
        self.planning_errors = []
        self.fractions = []
        self.move_after_plan = False
        self.fraction = 1.0
        self.angles = list(map(float, self.start))
        self.server = Node('test_moveit_servers')
        self.move_action = ActionServer(self.server, MoveGroup, '/move_action', self.plan_joints)
        self.execute_action = ActionServer(self.server, ExecuteTrajectory, '/execute_trajectory', self.execute)
        self.controller = ActionServer(self.server, FollowJointTrajectory,
                           '/arm_group_controller/follow_joint_trajectory', self.control)
        self.service = self.server.create_service(GetCartesianPath, '/compute_cartesian_path', self.plan_cartesian)
        self.feedback = self.server.create_publisher(JointState, '/arm/joint_states', 10)
        self.server.create_timer(0.05, self.publish_feedback)
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.server)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()
        self.node = Node('test_moveit_arm_client')
        self.node.feedback_count = 0
        self.node.joint_positions = None
        self.node.create_subscription(JointState, '/arm/joint_states', self.receive_feedback, 10)
        self.client = MoveItArmClient(self.node)

    def tearDown(self):
        self.client.destroy()
        self.node.destroy_node()
        self.executor.shutdown()
        self.thread.join()
        self.move_action.destroy()
        self.execute_action.destroy()
        self.controller.destroy()
        self.server.destroy_node()

    def plan_joints(self, handle):
        self.requests.append(handle.request)
        result = MoveGroup.Result()
        if self.planning_errors:
            result.error_code.val = self.planning_errors.pop(0)
            handle.abort()
            return result
        result.error_code.val = 1
        target = [constraint.position for constraint in handle.request.request.goal_constraints[0].joint_constraints]
        result.planned_trajectory.joint_trajectory = JointTrajectory(
            joint_names=list(MOVEIT_JOINT_NAMES), points=[
                JointTrajectoryPoint(positions=list(self.angles), time_from_start=Duration(sec=0)),
                JointTrajectoryPoint(positions=target, time_from_start=Duration(sec=10)),
            ])
        handle.succeed()
        return result

    def plan_cartesian(self, request, response):
        self.requests.append(request)
        response.error_code.val = 1
        response.fraction = self.fractions.pop(0) if self.fractions else self.fraction
        response.solution.joint_trajectory = self.trajectory
        if self.move_after_plan:
            self.angles[0] += 0.1
        return response

    def execute(self, handle):
        self.executions.append(handle.request)
        result = ExecuteTrajectory.Result()
        if self.execution_error is not None:
            result.error_code.val = self.execution_error
            handle.abort()
            return result
        self.angles = list(handle.request.trajectory.joint_trajectory.points[-1].positions)
        self.angles[0] += self.execution_position_offset
        result.error_code.val = 1
        handle.succeed()
        return result

    def control(self, handle):
        result = FollowJointTrajectory.Result()
        handle.succeed()
        return result

    def publish_feedback(self):
        self.feedback.publish(JointState(name=list(JOINT_NAMES), position=list(self.angles)))

    def receive_feedback(self, message):
        self.node.joint_positions = dict(zip(message.name, message.position))
        self.node.feedback_count += 1

    def test_joint_goal_plans_and_executes(self):
        self.client.move_joints(self.start, self.path[-1], 12.0, speed_scale=1.0)
        self.assertTrue(self.requests[0].planning_options.plan_only)
        self.assertEqual(self.requests[0].request.max_velocity_scaling_factor, 1.0)
        self.assertEqual(self.requests[0].request.max_acceleration_scaling_factor, 1.0)
        self.assertEqual(len(self.requests[0].request.goal_constraints[0].joint_constraints), 6)
        self.assertEqual(len(self.executions), 1)
        self.assertGreaterEqual(self.executions[0].trajectory.joint_trajectory.points[-1].time_from_start.sec, 12)

    def test_cartesian_goal_uses_brush_tip_and_checks_collisions(self):
        self.client.move_cartesian(self.start, self.target, BRUSH_HEAD_OFFSET, [], flange_waypoints(self.path), 10.0,
                                   speed_scale=0.75)
        request = self.requests[0]
        self.assertEqual(request.header.frame_id, 'g_base')
        self.assertEqual(request.link_name, 'joint6_flange')
        self.assertTrue(request.avoid_collisions)
        self.assertEqual(request.max_velocity_scaling_factor, 0.75)
        self.assertEqual(request.max_acceleration_scaling_factor, 0.75)
        self.assertEqual(len(request.waypoints), len(self.path) - 1)
        self.assertEqual(len(self.executions), 1)

    def test_invalid_speed_scale_is_rejected_without_execution(self):
        for value in (0.0, -0.1, 1.1, float('nan')):
            with self.assertRaises(ValueError):
                self.client.move_joints(self.start, self.path[-1], 5.0, speed_scale=value)
            with self.assertRaises(ValueError):
                self.client.move_cartesian(self.start, self.target, BRUSH_HEAD_OFFSET, [],
                                           flange_waypoints(self.path), 5.0, speed_scale=value)
        self.assertEqual(self.requests, [])
        self.assertEqual(self.executions, [])

    def test_partial_cartesian_path_is_not_executed(self):
        self.fraction = 0.5
        with self.assertRaises(RuntimeError):
            self.client.move_cartesian(self.start, self.target, BRUSH_HEAD_OFFSET, [], flange_waypoints(self.path), 10.0)
        self.assertEqual(self.executions, [])
        self.assertEqual(len(self.requests), 3)

    def test_partial_cartesian_plan_is_retried_before_execution(self):
        self.fractions = [0.5, 1.0]
        self.client.move_cartesian(self.start, self.target, BRUSH_HEAD_OFFSET, [], flange_waypoints(self.path), 10.0)
        self.assertEqual(len(self.requests), 2)
        self.assertEqual(len(self.executions), 1)

    def test_timed_out_joint_planning_is_retried(self):
        self.planning_errors = [-6]
        self.client.move_joints(self.start, self.path[-1], 12.0)
        self.assertEqual(len(self.requests), 2)
        self.assertEqual(len(self.executions), 1)

    def test_planning_retry_stops_if_arm_moved(self):
        self.fraction = 0.5
        self.move_after_plan = True
        with self.assertRaisesRegex(RuntimeError, 'Arm moved after planning'):
            self.client.move_cartesian(self.start, self.target, BRUSH_HEAD_OFFSET, [], flange_waypoints(self.path), 10.0)
        self.assertEqual(len(self.requests), 1)
        self.assertEqual(self.executions, [])

    def test_invalid_start_is_not_retried(self):
        self.planning_errors = [-10]
        with self.assertRaises(MoveItActionError):
            self.client.move_joints(self.start, self.path[-1], 12.0)
        self.assertEqual(len(self.requests), 1)
        self.assertEqual(self.executions, [])

    def test_execution_failure_preserves_stage_and_code(self):
        self.execution_error = -4
        with self.assertRaises(MoveItActionError) as raised:
            self.client.move_cartesian(self.start, self.target, BRUSH_HEAD_OFFSET, [], flange_waypoints(self.path), 10.0)
        self.assertEqual((raised.exception.stage, raised.exception.code), ('execution', -4))
        self.assertEqual(len(self.executions), 1)

    def test_execution_timeout_is_not_retried(self):
        self.execution_error = -6
        with self.assertRaises(MoveItActionError) as raised:
            self.client.move_cartesian(self.start, self.target, BRUSH_HEAD_OFFSET, [], flange_waypoints(self.path), 10.0)
        self.assertEqual((raised.exception.stage, raised.exception.code), ('execution', -6))
        self.assertEqual(len(self.executions), 1)

    def test_stale_joint_feedback_prevents_execution(self):
        self.angles[0] += 0.1
        from moveit_msgs.msg import RobotTrajectory
        trajectory = RobotTrajectory(joint_trajectory=self.trajectory)
        with self.assertRaisesRegex(RuntimeError, 'Arm moved after planning'):
            self.client.execute(trajectory, 10.0)
        self.assertEqual(self.executions, [])

    def test_existing_joint_command_uses_moveit_backend(self):
        result = subprocess.run(
            [sys.executable, '-c', 'from arm_control.arm_joint_angles import main; raise SystemExit(main())',
             '--1', '11', '--duration', '12', '--speed-scale', '1.0'], capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(len(self.executions), 1)
        self.assertAlmostEqual(self.angles[0], math.radians(11))
        self.assertEqual(self.requests[0].request.max_velocity_scaling_factor, 1.0)
        self.assertTrue(np.allclose(self.angles[1:], self.start[1:]))

    def test_existing_sweep_command_uses_moveit_backend(self):
        result = subprocess.run(
            [sys.executable, '-c', 'from arm_control.arm_sweep import main; raise SystemExit(main())',
             '--x', str(self.target[0, 3]), '--duration', '10', '--speed-scale', '0.75'],
            capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(len(self.executions), 1)
        self.assertTrue(self.requests[0].avoid_collisions)
        self.assertEqual(self.requests[0].max_velocity_scaling_factor, 0.75)

    def test_sweep_fails_when_feedback_misses_tip_target(self):
        self.execution_position_offset = 0.1
        result = subprocess.run(
            [sys.executable, '-c', 'from arm_control.arm_sweep import main; raise SystemExit(main())',
             '--x', str(self.target[0, 3]), '--duration', '10'], capture_output=True, text=True, timeout=30)
        self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('position error', result.stdout + result.stderr)


if __name__ == '__main__':
    unittest.main()
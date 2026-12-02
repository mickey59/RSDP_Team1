import math
import unittest
from unittest.mock import patch

import numpy as np
from arm_control.arm_kinematics import forward_kinematics, pose_error, pose_matrix, rpy_from_rotation, solve_inverse_kinematics
from arm_control.arm_joint_angles import make_target_angles
from arm_control.arm_sweep import ArmSweep, interpolate_angles, make_target_pose, parse_arguments, plan_cartesian_path, validate_angles
from arm_control.joint_conventions import JOINT_NAMES
from arm_control.tool_geometry import BRUSH_HEAD_OFFSET
from sensor_msgs.msg import JointState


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


if __name__ == '__main__':
    unittest.main()
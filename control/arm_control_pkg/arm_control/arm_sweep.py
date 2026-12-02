import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray
from arm_control.arm_kinematics import (
    forward_kinematics, pose_matrix, rpy_from_rotation, solve_inverse_kinematics)
from arm_control.joint_conventions import JOINT_NAMES, command_error
from arm_control.tool_geometry import BRUSH_HEAD_OFFSET


def validate_angles(angles_degrees):
    message = JointState(name=list(JOINT_NAMES), position=[math.radians(angle) for angle in angles_degrees])
    error = command_error(message)
    if error:
        raise ValueError(error)
    return message


def interpolate_angles(start, end, fraction):
    progress = fraction ** 3 * (fraction * (fraction * 6 - 15) + 10)
    return [initial + (final - initial) * progress for initial, final in zip(start, end)]


class ArmSweep(Node):
    def __init__(self):
        super().__init__('arm_movement')
        self.publisher = self.create_publisher(JointState, '/arm/joint_commands', 10)
        self.joint_positions = None
        self.feedback_count = 0
        self.create_subscription(JointState, '/arm/joint_states', self.receive_joint_states, 10)
        self.marker_publisher = self.create_publisher(
            MarkerArray, '/arm/target_markers', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def receive_joint_states(self, message):
        if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
            return
        positions = dict(zip(message.name, message.position))
        if all(name in positions and math.isfinite(positions[name]) for name in JOINT_NAMES):
            self.joint_positions = positions
            self.feedback_count += 1

    def send_angles(self, angles_degrees):
        self.publisher.publish(validate_angles(angles_degrees))

    def at_angles(self, angles_degrees):
        return self.joint_positions is not None and all(
            abs(self.joint_positions[name] - math.radians(angle)) <= math.radians(2)
            for name, angle in zip(JOINT_NAMES, angles_degrees)
        )

    def show_target(self, target, frame):
        """Publish a sphere and RGB x/y/z axes at the target tool-tip pose."""
        origin = target[:3, 3]
        sphere = Marker(ns='target', id=0, type=Marker.SPHERE, action=Marker.ADD)
        sphere.header.frame_id = frame
        sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = map(float, origin)
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.02
        sphere.color.r, sphere.color.a = 1.0, 0.8
        markers = [sphere]
        for axis, colour in enumerate(((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))):
            arrow = Marker(ns='target', id=axis + 1, type=Marker.ARROW, action=Marker.ADD)
            arrow.header.frame_id = frame
            arrow.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
                            for p in (origin, origin + 0.06 * target[:3, axis])]
            arrow.scale.x, arrow.scale.y = 0.004, 0.008
            arrow.color.r, arrow.color.g, arrow.color.b = colour
            arrow.color.a = 1.0
            markers.append(arrow)
        self.marker_publisher.publish(MarkerArray(markers=markers))


def parse_arguments(argv=None):
    parser = argparse.ArgumentParser(
        description='Move the tool tip relative to the arm base; omitted coordinates stay in place.')
    for axis in ('x', 'y', 'z'):
        parser.add_argument(f'--{axis}', type=float, metavar='M', help=f'tip {axis} in metres')
    for axis in ('roll', 'pitch', 'yaw'):
        parser.add_argument(f'--{axis}', type=float, metavar='DEGREES', help=f'tip {axis} in degrees')
    parser.add_argument('--tool-offset', metavar='M', nargs=3, type=float, default=list(BRUSH_HEAD_OFFSET),
                        help='tool tip x y z in metres in the arm end (flange) frame (default: brush head)')
    parser.add_argument('--frame', default='mycobot_g_base', help='TF frame of the arm base for the marker')
    parser.add_argument('--duration', type=float, default=5.0, help='movement duration in seconds (default: 5)')
    arguments = parser.parse_args(remove_ros_args(args=sys.argv)[1:] if argv is None else argv)
    coordinates = [arguments.x, arguments.y, arguments.z]
    angles = [arguments.roll, arguments.pitch, arguments.yaw]
    if not any(value is not None for value in coordinates + angles):
        parser.error('specify at least one position coordinate or orientation angle')
    if not math.isfinite(arguments.duration) or arguments.duration <= 0:
        parser.error('duration must be a positive finite number')
    values = arguments.tool_offset + coordinates + angles
    if not all(math.isfinite(value) for value in values if value is not None):
        parser.error('position, orientation and tool offset must be finite')
    if (any(value is None for value in angles) and
            arguments.pitch is not None and not -90 <= arguments.pitch <= 90):
        parser.error('a partial pitch target must be between -90 and 90 degrees')
    return arguments


def make_target_pose(current, arguments):
    coordinates = [arguments.x, arguments.y, arguments.z]
    angles = [arguments.roll, arguments.pitch, arguments.yaw]
    position = [current[index, 3] if value is None else value for index, value in enumerate(coordinates)]
    current_rpy = rpy_from_rotation(current[:3, :3])
    orientation = [current_rpy[index] if value is None else math.radians(value)
                   for index, value in enumerate(angles)]
    return pose_matrix(position, orientation), [index for index, value in enumerate(angles) if value is not None]


def main():
    arguments = parse_arguments()

    rclpy.init()
    node = ArmSweep()
    try:
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and (node.publisher.get_subscription_count() == 0 or node.joint_positions is None):
            if time.monotonic() >= deadline:
                node.get_logger().error('No arm driver or joint feedback found')
                return
            rclpy.spin_once(node, timeout_sec=0.1)

        start = [node.joint_positions[name] for name in JOINT_NAMES]
        target, orientation_axes = make_target_pose(forward_kinematics(start, arguments.tool_offset), arguments)
        solution = solve_inverse_kinematics(
            target, start, arguments.tool_offset,
            orientation_axes=orientation_axes)
        if solution is None:
            node.show_target(target, arguments.frame)
            node.get_logger().error('No solution found within the joint limits; target may be unreachable')
            return
        node.show_target(forward_kinematics(solution, arguments.tool_offset), arguments.frame)
        start = [math.degrees(angle) for angle in start]
        end = [math.degrees(angle) for angle in solution]
        node.get_logger().info('Moving to joint angles (degrees): ' + ', '.join(f'{angle:.1f}' for angle in end))

        start_time = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            elapsed = time.monotonic() - start_time
            fraction = min(elapsed / arguments.duration, 1.0)
            node.send_angles(interpolate_angles(start, end, fraction))
            if fraction >= 1.0:
                break
            time.sleep(min(0.05, arguments.duration - elapsed))

        feedback_count = node.feedback_count
        settle_end = time.monotonic() + 2.0
        while (rclpy.ok() and time.monotonic() < settle_end and
               (node.feedback_count == feedback_count or not node.at_angles(end))):
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.feedback_count == feedback_count or not node.at_angles(end):
            node.get_logger().warn('Arm has not reached the commanded joint angles; reporting the latest feedback')
        reached = forward_kinematics([node.joint_positions[name] for name in JOINT_NAMES], arguments.tool_offset)
        x, y, z = reached[:3, 3]
        roll, pitch, yaw = (math.degrees(angle) for angle in rpy_from_rotation(reached[:3, :3]))
        node.get_logger().info(f'Tip at x={x:.3f} y={y:.3f} z={z:.3f} m, '
                               f'roll={roll:.1f} pitch={pitch:.1f} yaw={yaw:.1f} deg')

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
    # ros2 run arm_control_pkg sweep_arm --x 0.43 --y 0.0 --z -0.02 --pitch 0.0 --yaw -90.0
    # ros2 run arm_control_pkg sweep_arm --x 0.3 --y 0.0 --z -0.02 --pitch 0.0 --yaw -90.0
    # ros2 run arm_control_pkg sweep_arm --x 0.26 --y -0.18 --z -0.02 --pitch 0.0 --yaw 0.0
    # ros2 run arm_control_pkg sweep_arm --x 0.26 --y -0.18 --z -0.06 --pitch 0.0 --yaw 0.0
    # ros2 run arm_control_pkg sweep_arm --x 0.26 --y -0.05 --z -0.06 --pitch 0.0 --yaw 0.0
    # ros2 run arm_control_pkg sweep_arm --x 0.26 --y 0.025 --z -0.05 --pitch 0.0 --yaw 0.0
    # ros2 run arm_control_pkg sweep_arm --x 0.26 --y 0.1 --z -0.04 --pitch 0.0 --yaw 0.0
    # ros2 run arm_control_pkg sweep_arm --x 0.26 --y 0.2 --z -0.03 --pitch 0.0 --yaw 0.0
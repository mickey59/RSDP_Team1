"""Move selected arm joints to angles while holding the others in place."""

import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState

from arm_control.joint_conventions import JOINT_LIMITS, JOINT_NAMES, command_error
from arm_control.moveit_commands import MoveItArmClient, wait_for_backend


def make_target_angles(current_angles, requested_angles):
    target = list(current_angles)
    for name, degrees in requested_angles.items():
        target[JOINT_NAMES.index(name)] = math.radians(degrees)
    return target


def interpolate_angles(start, end, fraction):
    progress = fraction ** 3 * (fraction * (fraction * 6 - 15) + 10)
    return [initial + (final - initial) * progress for initial, final in zip(start, end)]


class JointAngleCommander(Node):
    def __init__(self):
        super().__init__('arm_joint_angle_command')
        self.publisher = self.create_publisher(JointState, '/arm/joint_commands', 10)
        self.joint_positions = None
        self.feedback_count = 0
        self.create_subscription(JointState, '/arm/joint_states', self.receive_joint_states, 10)

    def receive_joint_states(self, message):
        if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
            return
        positions = dict(zip(message.name, message.position))
        if all(name in positions and math.isfinite(positions[name]) for name in JOINT_NAMES):
            self.joint_positions = positions
            self.feedback_count += 1

    def send_angles(self, angles):
        message = JointState(name=list(JOINT_NAMES), position=list(angles))
        error = command_error(message)
        if error:
            raise ValueError(error)
        self.publisher.publish(message)


def main():
    parser = argparse.ArgumentParser(
        description='Move selected arm joints to angles in degrees; unspecified joints stay in place.')
    for number, name in enumerate(JOINT_NAMES, start=1):
        parser.add_argument(f'--{number}', dest=name, type=float, metavar='DEGREES',
                            help=f'target angle for joint {number}')
    parser.add_argument('--duration', type=float, default=5.0,
                        help='movement duration in seconds (default: 5)')
    parser.add_argument('--speed-scale', type=float, default=0.5,
                        help='MoveIt velocity and acceleration scale, 0 to 1 (default: 0.5)')
    arguments = parser.parse_args(remove_ros_args(args=sys.argv)[1:])

    requested = {name: getattr(arguments, name) for name in JOINT_NAMES
                 if getattr(arguments, name) is not None}
    if not requested:
        parser.error('specify at least one joint angle, for example --2 -40')
    if not math.isfinite(arguments.duration) or arguments.duration <= 0:
        parser.error('duration must be a positive finite number')
    if not math.isfinite(arguments.speed_scale) or not 0 < arguments.speed_scale <= 1:
        parser.error('speed-scale must be greater than 0 and at most 1')
    for name, degrees in requested.items():
        radians = math.radians(degrees)
        lower, upper = JOINT_LIMITS[name]
        if not math.isfinite(degrees) or not lower <= radians <= upper:
            number = JOINT_NAMES.index(name) + 1
            parser.error(f'angle for joint {number} is outside its limits')

    rclpy.init()
    node = JointAngleCommander()
    moveit = None
    try:
        backend = wait_for_backend(node, node.publisher)
        start = [node.joint_positions[name] for name in JOINT_NAMES]
        target = make_target_angles(start, requested)
        node.get_logger().info('Setting ' + ', '.join(
            f'joint {JOINT_NAMES.index(name) + 1} to {degrees:.1f} deg'
            for name, degrees in requested.items()))

        if backend == 'moveit':
            if all(abs(initial - final) < 1e-6 for initial, final in zip(start, target)):
                node.get_logger().info('Arm is already at the requested angles')
                return
            moveit = MoveItArmClient(node)
            moveit.move_joints(start, target, arguments.duration, speed_scale=arguments.speed_scale)
        else:
            if arguments.speed_scale != 0.5:
                node.get_logger().warning('speed-scale applies to MoveIt only; use --duration for simulation')
            start_time = time.monotonic()
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.01)
                elapsed = time.monotonic() - start_time
                fraction = min(elapsed / arguments.duration, 1.0)
                node.send_angles(interpolate_angles(start, target, fraction))
                if fraction >= 1.0:
                    break
                time.sleep(min(0.04, arguments.duration - elapsed))
        feedback_count = node.feedback_count
        settle_end = time.monotonic() + 2.0
        while rclpy.ok() and time.monotonic() < settle_end:
            if (node.feedback_count > feedback_count and all(
                    abs(node.joint_positions[name] - angle) <= math.radians(2)
                    for name, angle in zip(JOINT_NAMES, target))):
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        measured = [node.joint_positions[name] for name in JOINT_NAMES]
        if node.feedback_count == feedback_count or any(
                abs(actual - angle) > math.radians(2) for actual, angle in zip(measured, target)):
            node.get_logger().warning('Arm has not reached the requested joint angles')
        node.get_logger().info('Measured joint angles (degrees): ' + ', '.join(
            f'{math.degrees(angle):.1f}' for angle in measured))
    except (ImportError, RuntimeError, ValueError) as error:
        node.get_logger().error(str(error))
        return 1
    except KeyboardInterrupt:
        pass
    finally:
        if moveit is not None:
            moveit.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
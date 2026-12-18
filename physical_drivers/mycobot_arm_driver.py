"""Experimental ROS joint interface for a serial-connected MyCobot 280."""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from arm_control.joint_conventions import JOINT_NAMES, command_error


class MyCobotArmDriver(Node):
    def __init__(self, arm_factory=None):
        super().__init__('mycobot_arm_driver')
        self.declare_parameter('port', '')
        self.declare_parameter('baud', 1000000)
        self.declare_parameter('speed', 10)
        self.declare_parameter('enable_motion', False)
        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        self.speed = self.get_parameter('speed').value
        self.enable_motion = self.get_parameter('enable_motion').value
        if not port or baud <= 0 or not 1 <= self.speed <= 100:
            raise ValueError('Set a serial port, positive baud rate and speed from 1 to 100')
        if arm_factory is None:
            from pymycobot.mycobot280 import MyCobot280
            arm_factory = MyCobot280
        self.arm = arm_facMyCobot280tory(port, baud)
        self.last_feedback_time = None
        self.feedback_publisher = self.create_publisher(JointState, '/arm/joint_states', 10)
        self.create_subscription(JointState, '/arm/joint_commands', self.command, 10)
        self.create_timer(0.5, self.read_feedback)
        if not self.enable_motion:
            self.get_logger().warning('Read-only mode: arm motion commands are disabled')

    def read_feedback(self):
        try:
            angles = self.arm.get_angles()
            if (not isinstance(angles, (list, tuple)) or len(angles) != len(JOINT_NAMES) or
                    not all(isinstance(angle, (int, float)) and math.isfinite(angle) for angle in angles)):
                self.last_feedback_time = None
                self.get_logger().warning('MyCobot returned invalid joint feedback')
                return
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = list(JOINT_NAMES)
            message.position = [math.radians(angle) for angle in angles]
            self.feedback_publisher.publish(message)
            self.last_feedback_time = time.monotonic()
        except Exception as error:
            self.last_feedback_time = None
            self.get_logger().error(f'Failed to read MyCobot joint feedback: {error}')

    def command(self, message):
        error = command_error(message)
        if error:
            self.get_logger().warning(error)
            return
        if not self.enable_motion:
            self.get_logger().warning('Arm motion is disabled')
            return
        if self.last_feedback_time is None or time.monotonic() - self.last_feedback_time > 2.0:
            self.get_logger().warning('Arm motion rejected: no recent valid feedback')
            return
        try:
            for name, position in zip(message.name, message.position):
                self.arm.send_angle(JOINT_NAMES.index(name) + 1, math.degrees(position), self.speed)
        except Exception as error:
            self.get_logger().error(f'MyCobot command failed; earlier joints may have moved: {error}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MyCobotArmDriver()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.arm.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
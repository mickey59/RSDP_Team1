"""Example joint movement for either arm driver."""

import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from arm_joint_conventions.joint_conventions import JOINT_NAMES, command_error


class ArmMovement(Node):
    def __init__(self):
        super().__init__('arm_movement')
        self.publisher = self.create_publisher(JointState, '/arm/joint_commands', 10)

    def send_angles(self, angles_degrees):
        message = JointState(name=list(JOINT_NAMES),
                             position=[math.radians(angle) for angle in angles_degrees])
        error = command_error(message)
        if error:
            raise ValueError(error)
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = ArmMovement()
    try:
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and node.publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                node.get_logger().error('No arm driver found')
                return
            rclpy.spin_once(node, timeout_sec=0.1)
        node.get_logger().info('Sending example joint angles')
        node.send_angles([60, -50, 30, 0, 0, 0])
        time.sleep(5)
        node.get_logger().info('Sending zero angles')
        node.send_angles([0, 0, 0, 0, 0, 0])
        time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
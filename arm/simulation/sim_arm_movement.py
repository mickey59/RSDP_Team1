"""Example joint movement for either Gazebo arm simulation."""

import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class SimArmMovement(Node):
    def __init__(self):
        super().__init__('sim_arm_movement')
        self.publisher = self.create_publisher(JointState, '/arm/joint_commands', 10)

    def send_angles(self, angles_degrees):
        message = JointState()
        message.name = [f'arm_joint_{number}' for number in range(1, 7)]
        message.position = [math.radians(angle) for angle in angles_degrees]
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = SimArmMovement()
    try:
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and node.publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                node.get_logger().error('No simulation arm controller found; start a simulation first')
                return
            rclpy.spin_once(node, timeout_sec=0.1)
        node.get_logger().info('Sending example joint angles')
        node.send_angles([20, -25, 30, 0, 0, 0])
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
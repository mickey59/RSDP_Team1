"""Move the rover forward 20 cm using odometry."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class RoverMovement(Node):
    def __init__(self):
        super().__init__('rover_movement')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.receive_odometry, 10)
        self.pose = None

    def receive_odometry(self, message):
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        values = (position.x, position.y, orientation.x, orientation.y,
                  orientation.z, orientation.w)
        if not all(math.isfinite(value) for value in values):
            return
        length = math.sqrt(sum(value * value for value in values[2:]))
        if length == 0:
            return
        x, y, z, w = (value / length for value in values[2:])
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.pose = (position.x, position.y, yaw, time.monotonic())

    def move_forward(self):
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and (self.pose is None or self.publisher.get_subscription_count() == 0):
            if time.monotonic() >= deadline:
                self.get_logger().error('No rover driver or odometry found')
                return False
            rclpy.spin_once(self, timeout_sec=0.1)

        if not rclpy.ok() or self.pose is None:
            return False
        start_x, start_y, start_yaw, _ = self.pose
        deadline = time.monotonic() + 20.0
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            x, y, _, updated = self.pose
            if time.monotonic() - updated > 1.0 or time.monotonic() >= deadline:
                self.get_logger().error('Odometry stopped or movement timed out')
                return False
            distance = (x - start_x) * math.cos(start_yaw) + (y - start_y) * math.sin(start_yaw)
            if distance >= 0.20:
                self.get_logger().info(f'Moved forward {distance:.3f} m')
                return True
            command = Twist()
            command.linear.x = min(0.10, max(0.025, (0.20 - distance) * 0.8))
            self.publisher.publish(command)
        return False


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = RoverMovement()
    try:
        return 0 if node.move_forward() else 1
    except KeyboardInterrupt:
        return 1
    finally:
        node.publisher.publish(Twist())
        time.sleep(0.2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


class LeoBridgeNode(Node):
    def __init__(self):
        super().__init__('leo_bridge_node')

        # Publishers and Subscribers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu/data', self.imu_callback, 10)

        self.get_logger().info('Leo Rover Bridge Node Initialized.')

    def odom_callback(self, msg: Odometry):
        self.get_logger().info(f'Received odometry: {msg}')

    def imu_callback(self, msg: Imu):
        self.get_logger().info(f'Received IMU data: {msg}')


def main(args=None):
    rclpy.init(args=args)
    node = LeoBridgeNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        # Do not fucking do a shutdown we want it to quit cleanly.
        print(e)


if __name__ == '__main__':
    main()

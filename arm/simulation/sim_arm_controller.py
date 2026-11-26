"""Translate named ROS joint commands to the simulated arm controllers."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from arm_control.joint_interface import ARM_JOINTS, ARM_PREFIX, command_error


class SimArmController(Node):
    def __init__(self):
        super().__init__('sim_arm_controller')
        self.feedback_names = {ARM_PREFIX + urdf_joint: name for name, urdf_joint, _, _ in ARM_JOINTS}
        self.feedback_publisher = self.create_publisher(JointState, '/arm/joint_states', 10)
        self.joint_publishers = {
            name: self.create_publisher(
                Float64, f'/model/leo_rover/joint/{ARM_PREFIX}{urdf_joint}/cmd_pos', 10)
            for name, urdf_joint, _, _ in ARM_JOINTS
        }
        self.create_subscription(JointState, '/arm/joint_commands', self.command, 10)
        self.create_subscription(JointState, '/arm/sim_joint_states', self.feedback, 10)

    def command(self, message):
        error = command_error(message)
        if error:
            self.get_logger().warning(error)
            return
        for name, position in zip(message.name, message.position):
            self.joint_publishers[name].publish(Float64(data=position))

    def feedback(self, message):
        if (len(message.name) != len(self.feedback_names) or
                len(message.position) != len(message.name) or
                set(message.name) != set(self.feedback_names)):
            return
        result = JointState()
        result.header = message.header
        result.name = [self.feedback_names[name] for name in message.name]
        result.position = message.position
        result.velocity = message.velocity
        result.effort = message.effort
        self.feedback_publisher.publish(result)


def main(args=None):
    rclpy.init(args=args)
    node = SimArmController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
"""Translate the shared arm interface to Gazebo joint topics."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from arm_joint_conventions.joint_conventions import JOINT_NAMES, command_error
from rover_simulation.arm_model import ARM_PREFIX, URDF_JOINT_NAMES


class SimArmDriver(Node):
    def __init__(self):
        super().__init__('sim_arm_driver')
        self.feedback_names = {
            ARM_PREFIX + urdf_joint: name
            for name, urdf_joint in URDF_JOINT_NAMES.items()
        }
        self.feedback_publisher = self.create_publisher(JointState, '/arm/joint_states', 10)
        self.joint_publishers = {
            name: self.create_publisher(
                Float64,
                f'/model/leo_rover/joint/{ARM_PREFIX}{URDF_JOINT_NAMES[name]}/cmd_pos',
                10)
            for name in JOINT_NAMES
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
        if len(message.name) != len(message.position):
            return
        indices = [index for index, name in enumerate(message.name) if name in self.feedback_names]
        if (len(indices) != len(self.feedback_names) or
                len({message.name[index] for index in indices}) != len(self.feedback_names)):
            return
        result = JointState()
        result.header = message.header
        result.name = [self.feedback_names[message.name[index]] for index in indices]
        result.position = [message.position[index] for index in indices]
        if len(message.velocity) == len(message.name):
            result.velocity = [message.velocity[index] for index in indices]
        if len(message.effort) == len(message.name):
            result.effort = [message.effort[index] for index in indices]
        self.feedback_publisher.publish(result)


def main(args=None):
    rclpy.init(args=args)
    node = SimArmDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
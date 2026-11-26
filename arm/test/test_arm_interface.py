import math

import pytest
import rclpy
from sensor_msgs.msg import JointState

from arm_control.joint_interface import ARM_JOINTS, ARM_PREFIX, JOINT_NAMES, command_error
from arm_control.physical.mycobot_arm_driver import MyCobotArmDriver
from arm_control.simulation.sim_arm_controller import SimArmController


class FakeArm:
    def __init__(self, port, baud):
        self.commands = []
        self.angles = [0, 10, 20, 30, 40, 50]

    def get_angles(self):
        return self.angles

    def send_angle(self, joint, degree, speed):
        self.commands.append((joint, degree, speed))


class CapturePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


@pytest.fixture
def ros():
    rclpy.init(args=['--ros-args', '-p', 'port:=/dev/mock'])
    yield
    rclpy.shutdown()


def test_joint_command_validation():
    assert command_error(JointState(name=['arm_joint_1'], position=[0.1])) is None
    assert command_error(JointState(name=['arm_joint_1'], position=[]))
    assert command_error(JointState(name=['arm_joint_1', 'arm_joint_1'], position=[0.1, 0.2]))
    assert command_error(JointState(name=['unknown'], position=[0.1]))
    assert command_error(JointState(name=['arm_joint_1'], position=[float('nan')]))
    assert command_error(JointState(name=['arm_joint_1', 'arm_joint_2'], position=[0.1, 20.0]))


def test_sim_feedback_names(ros):
    node = SimArmController()
    try:
        node.feedback_publisher = CapturePublisher()
        names = [ARM_PREFIX + entry[1] for entry in ARM_JOINTS]
        node.feedback(JointState(name=names, position=[0.1] * 6))
        assert node.feedback_publisher.messages[0].name == list(JOINT_NAMES)
        node.feedback(JointState(name=names[:-1], position=[0.1] * 5))
        assert len(node.feedback_publisher.messages) == 1
    finally:
        node.destroy_node()


def test_hardware_driver_safety_and_units(ros):
    node = MyCobotArmDriver(arm_factory=FakeArm)
    try:
        node.feedback_publisher = CapturePublisher()
        command = JointState(name=['arm_joint_2'], position=[math.pi / 2])
        node.read_feedback()
        feedback = node.feedback_publisher.messages[0]
        assert feedback.name == list(JOINT_NAMES)
        assert feedback.position[1] == pytest.approx(math.radians(10))
        node.command(command)
        assert not node.arm.commands
        node.enable_motion = True
        node.last_feedback_time = None
        node.command(command)
        assert not node.arm.commands
        node.read_feedback()
        node.command(command)
        assert node.arm.commands == [(2, 90.0, 10)]
        node.command(JointState(name=['arm_joint_1', 'arm_joint_2'], position=[0.1, 20.0]))
        assert len(node.arm.commands) == 1
        node.arm.angles = None
        node.read_feedback()
        node.command(command)
        assert len(node.arm.commands) == 1
    finally:
        node.destroy_node()
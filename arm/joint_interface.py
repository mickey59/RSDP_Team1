"""Joint names, limits and command validation shared by both arm backends."""

import math

ARM_PREFIX = 'mycobot_'
ARM_JOINTS = (
    ('arm_joint_1', 'joint2_to_joint1', -2.9321, 2.9321),
    ('arm_joint_2', 'joint3_to_joint2', -2.4434, 2.4434),
    ('arm_joint_3', 'joint4_to_joint3', -2.6179, 2.6179),
    ('arm_joint_4', 'joint5_to_joint4', -2.6179, 2.6179),
    ('arm_joint_5', 'joint6_to_joint5', -2.7052, 2.7925),
    ('arm_joint_6', 'joint6output_to_joint6', -3.14159, 3.14159),
)
JOINT_LIMITS = {name: (lower, upper) for name, _, lower, upper in ARM_JOINTS}
JOINT_NAMES = tuple(JOINT_LIMITS)


def command_error(message):
    if not message.name or len(message.name) != len(message.position):
        return 'Joint names and positions must have equal, nonzero lengths'
    if len(set(message.name)) != len(message.name):
        return 'Duplicate joint names in arm command'
    for name, position in zip(message.name, message.position):
        if name not in JOINT_LIMITS:
            return f'Unknown arm joint: {name}'
        lower, upper = JOINT_LIMITS[name]
        if not math.isfinite(position) or not lower <= position <= upper:
            return f'Invalid position for {name}: {position}'
    return None
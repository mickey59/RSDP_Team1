"""Arm joint names, limits and command validation."""

import math

JOINT_LIMITS = {
    'arm_joint_1': (-2.9321, 2.9321),
    'arm_joint_2': (-2.4434, 2.4434),
    'arm_joint_3': (-2.6179, 2.6179),
    'arm_joint_4': (-2.6179, 2.6179),
    'arm_joint_5': (-2.7052, 2.7925),
    'arm_joint_6': (-3.14159, 3.14159),
}
JOINT_NAMES = tuple(JOINT_LIMITS)


def interpolate_positions(start, end, start_velocity, end_velocity, duration, fraction):
    fraction = max(0.0, min(1.0, fraction))
    if not start_velocity or not end_velocity:
        return [initial + fraction * (final - initial) for initial, final in zip(start, end)]
    fraction_squared = fraction * fraction
    fraction_cubed = fraction_squared * fraction
    return [
        (2 * fraction_cubed - 3 * fraction_squared + 1) * initial
        + (fraction_cubed - 2 * fraction_squared + fraction) * duration * initial_velocity
        + (-2 * fraction_cubed + 3 * fraction_squared) * final
        + (fraction_cubed - fraction_squared) * duration * final_velocity
        for initial, final, initial_velocity, final_velocity in zip(start, end, start_velocity, end_velocity)
    ]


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
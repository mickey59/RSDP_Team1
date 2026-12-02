"""Forward and numerical inverse kinematics for the MyCobot 280 Pi, relative to its base."""

import math

import numpy as np

from arm_control.joint_conventions import JOINT_LIMITS, JOINT_NAMES

HALF_PI = 1.5708  # same rounded value as the URDF, so this matches the simulated arm
# (xyz, rpy) of each joint origin in the parent frame, from mycobot_280_pi.urdf; every joint rotates about its local z.
JOINT_ORIGINS = (
    ((0.0, 0.0, 0.13956), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, -0.001), (0.0, HALF_PI, -HALF_PI)),
    ((-0.1104, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ((-0.096, 0.0, 0.06462), (0.0, 0.0, -HALF_PI)),
    ((0.0, -0.07318, -0.001), (HALF_PI, -HALF_PI, 0.0)),
    ((0.0, 0.0456, 0.0), (-HALF_PI, 0.0, 0.0)),
)
LOWER = np.array([JOINT_LIMITS[name][0] for name in JOINT_NAMES])
UPPER = np.array([JOINT_LIMITS[name][1] for name in JOINT_NAMES])


def rotation_from_rpy(roll, pitch, yaw):
    """Fixed-axis roll/pitch/yaw, the URDF convention: Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def rpy_from_rotation(rotation):
    """Inverse of rotation_from_rpy (roll, pitch, yaw in radians)."""
    pitch = -math.asin(max(-1.0, min(1.0, rotation[2, 0])))
    return (math.atan2(rotation[2, 1], rotation[2, 2]), pitch, math.atan2(rotation[1, 0], rotation[0, 0]))


def transform(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation
    return matrix


def pose_matrix(xyz, rpy):
    return transform(rotation_from_rpy(*rpy), xyz)


_ORIGIN_MATRICES = [pose_matrix(xyz, rpy) for xyz, rpy in JOINT_ORIGINS]


def forward_kinematics(joint_angles, tool_offset=(0.0, 0.0, 0.0)):
    """Pose of the tool tip in the base frame; tool_offset is in the flange frame."""
    result = np.eye(4)
    for origin, angle in zip(_ORIGIN_MATRICES, joint_angles):
        cosine, sine = math.cos(angle), math.sin(angle)
        spin = np.array([[cosine, -sine, 0, 0], [sine, cosine, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
        result = result @ origin @ spin
    return result @ transform(np.eye(3), tool_offset)


def pose_error(current, target):
    """Position error (m) stacked with the rotation vector (rad) taking current to target."""
    delta = target[:3, :3] @ current[:3, :3].T
    axis = 0.5 * np.array([delta[2, 1] - delta[1, 2], delta[0, 2] - delta[2, 0], delta[1, 0] - delta[0, 1]])
    sine = np.linalg.norm(axis)
    cosine = (np.trace(delta) - 1) / 2
    angle = math.atan2(sine, cosine)
    if sine > 1e-9:
        rotation_vector = axis * angle / sine
    elif cosine < 0:
        _, vectors = np.linalg.eigh((delta + delta.T) / 2)
        rotation_vector = vectors[:, -1] * angle
    else:
        rotation_vector = axis
    return np.concatenate([target[:3, 3] - current[:3, 3], rotation_vector])


def solve_inverse_kinematics(target, seed, tool_offset=(0.0, 0.0, 0.0), position_only=False,
                             position_tolerance=1e-3, angle_tolerance=math.radians(0.5),
                             movable_joints=None, orientation_axes=None):
    """Joint angles (rad) putting the tool tip at target, or None; tries seed first, then fixed random seeds.

    With position_only the target orientation is ignored. orientation_axes selects roll, pitch and yaw
    by 0-based index, or defaults to all three. movable_joints uses 1-based joint numbers."""
    axes = () if position_only else tuple(range(3) if orientation_axes is None else orientation_axes)
    if len(set(axes)) != len(axes) or any(axis not in range(3) for axis in axes):
        raise ValueError('orientation_axes must contain unique axis indices from 0 to 2')
    rows = 3 + len(axes)

    def error_for(angles):
        current = forward_kinematics(angles, tool_offset)
        if len(axes) == 3:
            return pose_error(current, target)
        position_error = target[:3, 3] - current[:3, 3]
        current_rpy = rpy_from_rotation(current[:3, :3])
        target_rpy = rpy_from_rotation(target[:3, :3])
        angle_errors = [math.atan2(math.sin(target_rpy[axis] - current_rpy[axis]),
                                   math.cos(target_rpy[axis] - current_rpy[axis])) for axis in axes]
        return np.concatenate([position_error, angle_errors])

    active = np.arange(6) if movable_joints is None else np.asarray(movable_joints, dtype=int) - 1
    if active.size == 0 or np.any(active < 0) or np.any(active >= 6) or len(set(active)) != len(active):
        raise ValueError('movable_joints must contain unique joint numbers from 1 to 6')
    fixed = np.setdiff1d(np.arange(6), active)
    seed_angles = np.clip(np.asarray(seed, dtype=float), LOWER, UPPER)
    random_seeds = np.random.default_rng(0).uniform(LOWER, UPPER, size=(30, 6))
    for start in [seed_angles, *random_seeds]:
        angles = np.clip(start, LOWER, UPPER)
        angles[fixed] = seed_angles[fixed]
        for _ in range(150):
            error = error_for(angles)
            if np.linalg.norm(error[:3]) < position_tolerance and (
                    not axes or np.linalg.norm(error[3:]) < angle_tolerance):
                return angles
            jacobian = np.empty((rows, len(active)))
            for column, joint in enumerate(active):
                nudged = angles.copy()
                nudged[joint] += 1e-6
                jacobian[:, column] = (error - error_for(nudged)) / 1e-6
            step = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 0.05 ** 2 * np.eye(rows), error)
            size = np.linalg.norm(step)
            if size > 0.3:
                step *= 0.3 / size
            angles[active] = np.clip(angles[active] + step, LOWER[active], UPPER[active])
    return None

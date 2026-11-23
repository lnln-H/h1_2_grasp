"""MuJoCo wxyz quaternion and XYZ Euler transforms."""

import mujoco
import numpy as np


def quat_matrix(quat):
    matrix = np.empty(9)
    mujoco.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


def rpy_quat(rpy):
    """Intrinsic XYZ roll/pitch/yaw: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = np.asarray(rpy) / 2
    cr, cp, cy = np.cos([r, p, y])
    sr, sp, sy = np.sin([r, p, y])
    return np.array(
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ]
    )


def quat_rpy(quat):
    m = quat_matrix(quat)
    return np.array([np.arctan2(m[2, 1], m[2, 2]), np.arcsin(np.clip(-m[2, 0], -1, 1)), np.arctan2(m[1, 0], m[0, 0])])


def finite_vector(value, size, name, *, error_template="{name}: expected {size} finite values"):
    """Require an exact shape and finite numeric values without reshaping input."""
    result = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(error_template.format(name=name, size=size))
    return result


def pose_matrix(rotation, translation):
    """Assemble T_parent_child from its rotation and translation."""
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation
    return matrix

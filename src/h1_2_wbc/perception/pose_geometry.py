"""Geometry conversions for ROS optical poses and MuJoCo world poses."""

import numpy as np

# MuJoCo's camera basis is right/up/back; ROS optical is right/down/forward.
_MUJOCO_FROM_ROS_OPTICAL = np.diag([1.0, -1.0, -1.0])


def rotation_from_xyzw(quaternion) -> np.ndarray:
    """Return a rotation matrix for a ROS geometry_msgs quaternion."""
    x, y, z, w = np.asarray(quaternion, dtype=float)
    norm = float(np.linalg.norm([x, y, z, w]))
    if norm < 1e-12:
        raise ValueError("Pose tracker returned a zero quaternion")
    x, y, z, w = np.array([x, y, z, w]) / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def quaternion_wxyz(rotation) -> np.ndarray:
    """Return a unit MuJoCo-style (w, x, y, z) quaternion."""
    R = np.asarray(rotation, dtype=float)
    trace = float(np.trace(R))
    if trace > 0:
        s = 2 * np.sqrt(trace + 1.0)
        q = np.array([0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s])
    else:
        axis = int(np.argmax(np.diag(R)))
        if axis == 0:
            s = 2 * np.sqrt(max(1.0 + R[0, 0] - R[1, 1] - R[2, 2], 1e-15))
            q = np.array([(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s])
        elif axis == 1:
            s = 2 * np.sqrt(max(1.0 + R[1, 1] - R[0, 0] - R[2, 2], 1e-15))
            q = np.array([(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s])
        else:
            s = 2 * np.sqrt(max(1.0 + R[2, 2] - R[0, 0] - R[1, 1], 1e-15))
            q = np.array([(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s])
    return q / np.linalg.norm(q)


def world_from_camera_pose(camera_position, camera_rotation, position_ros, orientation_xyzw):
    """Convert ``T_ros-optical_object`` into Newton/MuJoCo world coordinates."""
    return world_from_optical_pose(
        camera_position,
        np.asarray(camera_rotation, dtype=float) @ _MUJOCO_FROM_ROS_OPTICAL,
        position_ros, orientation_xyzw,
    )


def world_from_optical_pose(camera_position, camera_rotation, position_ros, orientation_xyzw):
    """Compose world-to-optical and optical-to-object poses, without axis flips."""
    R_world_optical = np.asarray(camera_rotation, dtype=float)
    p_world_camera = np.asarray(camera_position, dtype=float)
    R_world_object = R_world_optical @ rotation_from_xyzw(orientation_xyzw)
    p_world_object = p_world_camera + R_world_optical @ np.asarray(position_ros, dtype=float)
    return p_world_object, quaternion_wxyz(R_world_object)


def upright_cuboid_pose(quaternion):
    """Choose an upward-Z equivalent for a homogeneous symmetric cuboid.

    This uses geometry symmetry, not ground truth. It must not be used for
    objects whose opposite faces differ.
    """
    quaternion = np.asarray(quaternion, dtype=float)
    if (quaternion.shape != (4,) or not np.isfinite(quaternion).all()
            or np.linalg.norm(quaternion) < 1e-12):
        raise ValueError("Cuboid orientation must be a finite nonzero wxyz quaternion")
    w, x, y, z = quaternion
    rotation = rotation_from_xyzw([x, y, z, w])
    if rotation[2, 2] < 0.0:
        rotation = rotation @ np.diag([1.0, -1.0, -1.0])
    return quaternion_wxyz(rotation)

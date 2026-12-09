"""Sampling for the configured grasp placement region."""

import numpy as np


def sample_object_position(region, rng, world_z, pelvis_position=None, pelvis_rotation=None):
    """Sample world/pelvis XY while preserving the table-relative world height."""
    xy = sample_xy(region, rng)
    frame = region.get("frame", "world")
    if frame == "world":
        return np.r_[xy, world_z]
    if frame != "pelvis":
        raise ValueError("task.object_xy_region.frame must be world or pelvis")
    position = np.asarray(pelvis_position, dtype=float)
    rotation = np.asarray(pelvis_rotation, dtype=float)
    if (position.shape != (3,) or rotation.shape != (3, 3)
            or not np.isfinite(position).all() or not np.isfinite(rotation).all()
            or abs(rotation[2, 2]) < 1e-8):
        raise ValueError("Pelvis XY sampling requires a finite frame with a non-horizontal local Z axis")
    local_z = (world_z - position[2] - rotation[2, :2] @ xy) / rotation[2, 2]
    return position + rotation @ np.r_[xy, local_z]


def sample_xy(region, rng):
    """Draw one point from the configured placement region.

    Both shapes use uniform area density; the default ellipse removes the
    rectangular workspace's difficult diagonal corners.
    """
    center = np.asarray(region.center, dtype=float)
    if center.shape != (2,) or not np.isfinite(center).all():
        raise ValueError("task.object_xy_region center must contain two finite values")
    if region.shape == "rectangle":
        half = np.asarray(region.half_extents, dtype=float)
        if half.shape != (2,) or not np.isfinite(half).all() or np.any(half <= 0):
            raise ValueError("task.object_xy_region half_extents must be two positive finite values")
        return center + rng.uniform(-1.0, 1.0, size=2) * half
    if region.shape == "ellipse":
        radii = np.asarray(region.radii, dtype=float)
        if radii.shape != (2,) or not np.isfinite(radii).all() or np.any(radii <= 0):
            raise ValueError("task.object_xy_region radii must be two positive finite values")
        radius = np.sqrt(rng.random())  # Uniform density over the ellipse area.
        angle = rng.uniform(0.0, 2.0 * np.pi)
        return center + radius * radii * np.array([np.cos(angle), np.sin(angle)])
    raise ValueError("task.object_xy_region.shape must be rectangle or ellipse")

"""Shared pregrasp geometry for IK preflight and execution."""
import numpy as np
from h1_2_wbc.transforms import quat_matrix


def inward_grasp_target(position, object_position, object_quaternion, distance):
    """Advance toward the box through its XY face, along object-local +/-Z."""
    if not np.isfinite(distance) or distance < 0:
        raise ValueError('task.grasp_face_approach_m must be finite and non-negative')
    target = np.asarray(position, dtype=float).copy()
    if distance:
        normal = quat_matrix(object_quaternion)[:, 2]
        signed_distance = float(np.dot(target - object_position, normal))
        target -= np.copysign(distance, signed_distance) * normal
    return target


def above_object_target(grasp_position, object_quaternion, object_position,
                        *, clearance, retreat):
    """Move the elevated pregrasp farther from the box along its local +/-X."""
    if not np.isfinite(retreat) or retreat < 0:
        raise ValueError('task.above_object_x_retreat_m must be finite and non-negative')
    target = np.asarray(grasp_position, dtype=float) + [0., 0., clearance]
    if retreat:
        object_x = quat_matrix(object_quaternion)[:, 0]
        center = np.asarray(object_position, dtype=float)
        if center.shape != (3,) or not np.isfinite(center).all():
            raise ValueError('Object centre must be a finite 3-vector')
        # Both signs are equally outward on the X centre plane; use +X there.
        sign = 1. if np.dot(object_x, target - center) >= 0 else -1.
        target += sign * retreat * object_x
    return target

"""Select the cuboid's camera-facing approach using the taught pose pair."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from h1_2_wbc.poses import cuboid_symmetries
from h1_2_wbc.transforms import quat_matrix


# Distinct cuboid edge lengths permit half-turns, not axis permutations.
SYMMETRIES = np.array([quat_matrix(quaternion) for _, _, quaternion in cuboid_symmetries()])


def load_taught_object_frame(cfg, kin):
    """Existing pair captures already contain the measured teaching reference."""
    from h1_2_wbc.configuration import load_real_grasp_config, asset_path
    from h1_2_wbc.paths import PROJECT_DIR

    profile = load_real_grasp_config(cfg['grasp_program'], cfg['object_asset'], cfg['tuning_file'], side=cfg.get('grasp_side', 'right'))
    source = profile.task.grasp_pose
    if source is None:
        return None, None
    path = Path(source).expanduser()
    if not path.is_absolute():
        path = PROJECT_DIR / path if (PROJECT_DIR / path).is_file() else asset_path(path)
    payload = json.loads(path.read_text())
    if 'pregrasp_in_object' not in payload or 'object_in_pelvis_at_save' not in payload:
        return None, None  # Legacy templates retain their existing axis convention.
    if payload['object_asset'] != cfg['object_asset']:
        raise ValueError('Taught object-axis reference belongs to another object')
    quaternion = np.asarray(payload['object_in_pelvis_at_save']['quaternion_wxyz'])
    pelvis_object = Rotation.from_quat(quaternion[[1, 2, 3, 0]]).as_matrix()
    pelvis_foot = kin.pelvis_foot(payload['joint_positions_rad'], payload['hand_positions_normalized'])
    approach = (np.asarray(payload['pregrasp_in_object']['position_m'])
                - np.asarray(payload['wrist_in_object']['position_m']))
    return pelvis_foot[:3, :3].T @ pelvis_object, approach


def align_cuboid_rotation(measured, reference, approach, toward_camera):
    """Put the pregrasp-to-grasp segment on the recognition camera's side.

    Camera facing takes priority over physical-face identity. The reference
    only resolves ties between equally camera-facing symmetry branches.
    """
    candidates = measured @ SYMMETRIES
    directions = candidates @ approach
    scores = directions @ toward_camera
    scale = np.linalg.norm(approach) * np.linalg.norm(toward_camera)
    choices = np.flatnonzero(np.max(scores) - scores <= 1e-8 * scale)
    errors = Rotation.from_matrix(reference.T @ candidates).magnitude()
    order = choices[np.argsort(errors[choices])]
    return candidates[order[0]].copy(), int(order[0])

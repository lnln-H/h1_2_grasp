"""Offline preview of the simulation's two-paperbox-grasp selector.

Inputs are in the simulation world frame and the simulation table is used.
This program does not publish commands and must not be used for physical
collision clearance or to select a real-robot motion.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace

import mujoco
import numpy as np

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM / 'src'))
from functools import partial

from h1_2_wbc.transforms import finite_vector as _finite_vector
from h1_2_wbc.configuration import load_config
from h1_2_wbc.joints import JOINT_NAMES
from h1_2_wbc.model_builders.scene import build_scene
from h1_2_wbc.simulation.tasks.grasp.task import GraspTask


finite_vector = partial(_finite_vector, error_template="{name} must contain {size} finite values")

def preview(data):
    cfg = load_config(config_name='paperbox_grasp')
    q = finite_vector(data['joint_positions_rad'], 27, 'joint_positions_rad')
    position = finite_vector(data['object_position_world'], 3, 'object_position_world')
    quat = finite_vector(data['object_quaternion_wxyz'], 4, 'object_quaternion_wxyz')
    if not np.isclose(np.linalg.norm(quat), 1.0, atol=1e-3):
        raise ValueError('object quaternion must be normalized')
    # Explicitly supplied simulated-world base pose: never infer a real-world
    # pelvis/table transform from the nominal simulated geometry.
    pelvis = finite_vector(data['pelvis_position_world'], 3, 'pelvis_position_world')
    pelvis_quat = finite_vector(data['pelvis_quaternion_wxyz'], 4, 'pelvis_quaternion_wxyz')
    if not np.isclose(np.linalg.norm(pelvis_quat), 1.0, atol=1e-3):
        raise ValueError('pelvis quaternion must be normalized')
    with tempfile.TemporaryDirectory(prefix='grasp_preview_') as directory:
        scene, metadata = build_scene(cfg, directory)
        model = mujoco.MjModel.from_xml_path(str(scene))
        task = GraspTask(model, metadata, cfg)
        try:
            d = task.motion.data
            d.qpos[:] = model.qpos0
            address = model.joint('floating_base_joint').qposadr[0]
            d.qpos[address:address + 7] = np.r_[pelvis, pelvis_quat]
            for name, value in zip(JOINT_NAMES, q):
                d.qpos[model.joint(name).qposadr[0]] = value
            address = model.joint('object_free').qposadr[0]
            d.qpos[address:address + 7] = np.r_[position, quat]
            mujoco.mj_forward(model, d)
            task.saved_pose_candidates = task._load_pose_candidates()
            task.failed_grasp_rotation = None
            task.vision_localization = True
            task.vision_retry_events = []
            task.grasp_candidate_diagnostics = []
            task.curobo_fallback_events = []
            task._select_saved_pose(SimpleNamespace(object_position=position, object_quaternion=quat, time=0.0))
            return {'selected_template': str(task.pose_path), 'symmetry_deg': task.symmetry_angle,
                    'symmetry_axis': task.symmetry_axis,
                    'position_world': task.grasp.tolist(), 'rotation_world': task.grasp_rotation.tolist(),
                    'candidates': task.grasp_candidate_diagnostics}
        finally:
            task.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='JSON with joint, pelvis and object world poses')
    args = parser.parse_args()
    print('SIMULATION ONLY: tabletop is the fixed simulated table; not real-world clearance.', flush=True)
    print(json.dumps(preview(json.loads(args.input.read_text())), indent=2))

"""Calibrate and verify the fixed right-wrist-to-camera transform in simulation.

The simulator camera pose is used only by this calibration utility as the
calibration measurement.  Runtime perception uses robot FK plus the stored
hand-eye transform from ``config/perception/rgbd.yaml``.
"""

import json

import hydra
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from h1_2_wbc.configuration import CONFIG_DIR
from h1_2_wbc.model_builders.scene import build_scene
from h1_2_wbc.paths import PROJECT_DIR
from h1_2_wbc.transforms import quat_matrix


def run(config, samples=32, seed=7):
    scene, _ = build_scene(config, PROJECT_DIR / config.run.output_dir / "hand_eye_scene")
    model, data = mujoco.MjModel.from_xml_path(str(scene)), None
    reference = model.body(config.perception.hand_eye.reference_body).id
    camera = model.camera("wrist_camera").id
    joints = [
        model.joint(name).id
        for name in (
            "right_shoulder_pitch_joint",
            "right_shoulder_roll_joint",
            "right_shoulder_yaw_joint",
            "right_elbow_joint",
            "right_wrist_roll_joint",
            "right_wrist_pitch_joint",
            "right_wrist_yaw_joint",
        )
    ]
    rng = np.random.default_rng(seed)
    translations, rotations = [], []
    for _ in range(samples):
        data = mujoco.MjData(model)
        for joint in joints:
            low, high = model.jnt_range[joint]
            data.qpos[model.jnt_qposadr[joint]] = rng.uniform(max(low, -1.0), min(high, 1.0))
        mujoco.mj_forward(model, data)
        world_reference = data.xmat[reference].reshape(3, 3)
        reference_camera = world_reference.T @ data.cam_xmat[camera].reshape(3, 3)
        translations.append(world_reference.T @ (data.cam_xpos[camera] - data.xpos[reference]))
        rotations.append(Rotation.from_matrix(reference_camera))
    translation_samples = np.asarray(translations)
    rotation_samples = Rotation.concatenate(rotations)
    translation = translation_samples.mean(axis=0)
    rotation = rotation_samples.mean().as_matrix()
    configured_translation = np.asarray(config.perception.hand_eye.translation, dtype=float)
    configured_rotation = quat_matrix(np.asarray(config.perception.hand_eye.quaternion_wxyz, dtype=float))
    translation_error = np.linalg.norm(translation - configured_translation)
    rotation_error = Rotation.from_matrix(configured_rotation.T @ rotation).magnitude()
    spread_translation = np.max(np.linalg.norm(translation_samples - translation, axis=1))
    spread_rotation = np.max((rotation_samples * Rotation.from_matrix(rotation).inv()).magnitude())
    quaternion_xyzw = Rotation.from_matrix(rotation).as_quat()
    result = {
        "reference_body": model.body(reference).name,
        "samples": samples,
        "translation_m": translation.tolist(),
        "quaternion_wxyz": np.r_[quaternion_xyzw[3], quaternion_xyzw[:3]].tolist(),
        "sample_translation_spread_m": float(spread_translation),
        "sample_rotation_spread_rad": float(spread_rotation),
        "configured_translation_error_m": float(translation_error),
        "configured_rotation_error_rad": float(rotation_error),
    }
    if translation_error > 1e-9 or rotation_error > 1e-9:
        raise RuntimeError(f"Stored hand-eye calibration does not match the model: {result}")
    print(json.dumps(result, indent=2))
    return result


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="config")
def main(config):
    run(config)


if __name__ == "__main__":
    main()

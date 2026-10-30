"""在 MuJoCo Viewer 中预览正式实验使用的示教相对预抓取姿态。"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mujoco
import mujoco.viewer
import numpy as np

from grasp_env import H12_MJCF_PATH, PROJECT_DIR
from grasp_experiment import GraspExperiment
from robot_controller import RIGHT_ARM_JOINTS, MuJoCoRightArmIK


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--open-hand", action="store_true")
    args = parser.parse_args()

    robot_position = (-0.35, 0.0, 1.005)
    block_position = np.array((0.10233912, -0.12273689, 0.955), dtype=np.float64)
    block_yaw = np.deg2rad(8.4)
    object_quaternion = np.array((np.cos(block_yaw / 2.0), 0.0, 0.0, np.sin(block_yaw / 2.0)))

    ik = MuJoCoRightArmIK(H12_MJCF_PATH, robot_position)
    object_rotation = np.array(
        (
            (np.cos(block_yaw), -np.sin(block_yaw), 0.0),
            (np.sin(block_yaw), np.cos(block_yaw), 0.0),
            (0.0, 0.0, 1.0),
        )
    )
    target = block_position + object_rotation @ GraspExperiment.TUNED_PALM_POSITION_IN_OBJECT
    candidates = []
    for values in GraspExperiment.POSITION_IK_SEEDS:
        result = ik.solve(
            target,
            seed=dict(zip(RIGHT_ARM_JOINTS, values, strict=True)),
        )
        if result.success:
            candidates.append(result)
    if not candidates:
        raise RuntimeError("当前抓取姿态无可用 IK 解")
    result = min(candidates, key=lambda item: item.error_m)
    model = mujoco.MjModel.from_xml_path(str(PROJECT_DIR / "assets/h1_2_ftp/scene.xml"))
    data = mujoco.MjData(model)
    block_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "table_block_collision")
    # 与 grasp_experiment.py 的 75 x 160 x 70 mm 动态物块完全一致；
    # 这里若仍使用旧的 60 mm Y 尺寸，会让姿态预览产生误判。
    model.geom_size[block_geom] = (0.0375, 0.080, 0.035)
    block_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "table_block_freejoint")
    block_qpos = int(model.jnt_qposadr[block_joint])
    data.qpos[block_qpos : block_qpos + 3] = block_position
    data.qpos[block_qpos + 3 : block_qpos + 7] = object_quaternion

    for name in RIGHT_ARM_JOINTS:
        value = result.joint_positions[name]
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        data.qpos[model.jnt_qposadr[joint]] = value
    # 默认显示示教预张手型；--open-hand 则完全张开。
    if not args.open_hand:
        joint = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, "right_thumb_1_joint"
        )
        data.qpos[model.jnt_qposadr[joint]] = 0.253

    mujoco.mj_forward(model, data)
    print(
        "MuJoCo 示教预抓取预览："
        f"掌心相对物块={GraspExperiment.TUNED_PALM_POSITION_IN_OBJECT} m，"
        f"IK 误差={result.error_m * 1000:.2f} mm"
    )
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.sync()
        while viewer.is_running():
            time.sleep(0.05)


if __name__ == "__main__":
    main()

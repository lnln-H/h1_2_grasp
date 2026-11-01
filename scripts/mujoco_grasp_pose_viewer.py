"""在 MuJoCo Viewer 中预览正式实验使用的示教相对预抓取姿态。"""

from __future__ import annotations

import argparse
import time

import mujoco
import mujoco.viewer
import numpy as np

from h1_2_wbc.controllers.ftp_constants import POSITION_IK_SEEDS, RIGHT_ARM_JOINTS
from h1_2_wbc.controllers.ik import MuJoCoRightArmIK
from h1_2_wbc.models import load_table_scene, robot_xml_path
from h1_2_wbc.paths import DEFAULT_GRASP_POSE
from h1_2_wbc.poses import load_grasp_pose, quaternion_multiply, yaw_quaternion, yaw_rotation


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--open-hand", action="store_true")
    args = parser.parse_args()

    robot_position = (-0.35, 0.0, 1.005)
    saved = load_grasp_pose(DEFAULT_GRASP_POSE)
    block_position = np.array((*saved.recommended_block_xy, 0.955), dtype=np.float64)
    block_yaw = saved.recommended_block_yaw_rad
    object_quaternion = yaw_quaternion(block_yaw)

    ik = MuJoCoRightArmIK(robot_xml_path(), robot_position)
    object_rotation = yaw_rotation(block_yaw)
    target = block_position + object_rotation @ saved.wrist_position_in_object
    target_quaternion = quaternion_multiply(object_quaternion, saved.wrist_quaternion_in_object)
    candidates = []
    for values in POSITION_IK_SEEDS:
        result = ik.solve(
            target,
            seed=dict(zip(RIGHT_ARM_JOINTS, values, strict=True)),
            target_quaternion_wxyz=target_quaternion,
        )
        if result.success:
            candidates.append(result)
    if not candidates:
        raise RuntimeError("当前抓取姿态无可用 IK 解")
    result = min(candidates, key=lambda item: item.error_m)
    model = load_table_scene()
    data = mujoco.MjData(model)
    root = model.jnt_qposadr[model.joint("floating_base_joint").id]
    data.qpos[root : root + 3] = robot_position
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
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "right_thumb_1_joint")
        data.qpos[model.jnt_qposadr[joint]] = 0.253

    mujoco.mj_forward(model, data)
    print(
        "MuJoCo 示教预抓取预览："
        f"掌心相对物块={saved.wrist_position_in_object} m，"
        f"IK 误差={result.error_m * 1000:.2f} mm，"
        f"方向误差={np.rad2deg(result.orientation_error_rad):.2f}°"
    )
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.sync()
        while viewer.is_running():
            time.sleep(0.05)


if __name__ == "__main__":
    main()

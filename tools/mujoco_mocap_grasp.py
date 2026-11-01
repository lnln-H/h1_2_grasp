"""用 mocap 目标 + 动态腕部 + weld 执行 FTP 手抓取抬升验证。"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mujoco
import mujoco.viewer
import numpy as np


PROJECT_DIR = Path(__file__).resolve().parents[1]
DEFAULT_XML = PROJECT_DIR / "assets" / "h1_2_ftp" / "hand_debug_scene.xml"
DEFAULT_POSE = PROJECT_DIR / "grasp_poses" / "right_ftp_table_grasp.json"

PHYSICS_HZ = 500
CONTROL_HZ = 50
CONTROL_DECIMATION = PHYSICS_HZ // CONTROL_HZ
FINGER_KP = 45.0
# 50 Hz 下速度反馈保持一整个 20 ms 控制周期；过大的离散阻尼会造成
# 力矩正负翻转并丢失接触。1 N·m·s/rad 已通过悬停验证。
FINGER_KD = 1.0
FINGER_MAX_TORQUE = 18.0


def smoothstep(value: float) -> float:
    value = float(np.clip(value, 0.0, 1.0))
    return value * value * (3.0 - 2.0 * value)


class MocapGraspSimulation:
    """独立右手的真实动力学抓取状态机。"""

    def __init__(self, xml_path: Path, pose_path: Path) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(xml_path))
        # 手只与物块碰撞：关闭手内自碰撞，也避免桌面直接顶住手指。
        # 物块仍使用默认 contype=1 与桌面接触，并用 conaffinity=2 接收手。
        for geom_id in range(self.model.ngeom):
            body_id = int(self.model.geom_bodyid[geom_id])
            body_name = mujoco.mj_id2name(
                self.model, mujoco.mjtObj.mjOBJ_BODY, body_id
            ) or ""
            if body_name.startswith("right_") and self.model.geom_contype[geom_id]:
                self.model.geom_contype[geom_id] = 2
                self.model.geom_conaffinity[geom_id] = 0
            elif body_name == "debug_block":
                self.model.geom_conaffinity[geom_id] = 2
        expected_timestep = 1.0 / PHYSICS_HZ
        if not np.isclose(self.model.opt.timestep, expected_timestep):
            raise ValueError(
                f"场景 timestep={self.model.opt.timestep}，应为 {expected_timestep}"
            )
        if PHYSICS_HZ % CONTROL_HZ:
            raise ValueError("物理频率必须是控制频率的整数倍")

        self.data = mujoco.MjData(self.model)
        key = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_KEY, "tuned_pregrasp"
        )
        if key < 0:
            raise ValueError("场景缺少 tuned_pregrasp keyframe")
        mujoco.mj_resetDataKeyframe(self.model, self.data, key)

        target_body = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "hand_target"
        )
        self.mocap_id = int(self.model.body_mocapid[target_body])
        if self.mocap_id < 0:
            raise ValueError("hand_target 不是 mocap body")

        hand_joint = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_JOINT, "hand_freejoint"
        )
        block_joint = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_JOINT, "block_freejoint"
        )
        self.hand_qpos = int(self.model.jnt_qposadr[hand_joint])
        self.block_qpos = int(self.model.jnt_qposadr[block_joint])
        self.block_body = int(self.model.jnt_bodyid[block_joint])

        # weld 初始误差必须为零，避免第一步产生冲击。
        self.data.mocap_pos[self.mocap_id] = self.data.qpos[
            self.hand_qpos : self.hand_qpos + 3
        ]
        self.data.mocap_quat[self.mocap_id] = self.data.qpos[
            self.hand_qpos + 3 : self.hand_qpos + 7
        ]
        self.initial_target_position = self.data.mocap_pos[self.mocap_id].copy()
        self.initial_target_quaternion = self.data.mocap_quat[self.mocap_id].copy()
        self.initial_block_z = float(self.data.qpos[self.block_qpos + 2])

        payload = json.loads(pose_path.read_text(encoding="utf-8"))
        open_values = payload["finger_targets"]["open"]
        closed_values = payload["finger_targets"]["closed"]
        actuator_names = (
            "right_thumb_1_joint",
            "right_thumb_2_joint",
            "right_index_1_joint",
            "right_middle_1_joint",
            "right_ring_1_joint",
            "right_little_1_joint",
        )
        self.actuator_ids = np.array(
            [
                mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name
                )
                for name in actuator_names
            ],
            dtype=np.int32,
        )
        if np.any(self.actuator_ids < 0):
            raise ValueError("FTP 手主动关节 actuator 不完整")
        joint_ids = self.model.actuator_trnid[self.actuator_ids, 0]
        self.finger_qpos = self.model.jnt_qposadr[joint_ids].astype(np.int32)
        self.finger_dofs = self.model.jnt_dofadr[joint_ids].astype(np.int32)
        self.open_target = np.array(
            [float(open_values.get(name, 0.0)) for name in actuator_names]
        )
        self.closed_target = np.array(
            [float(closed_values[name]) for name in actuator_names]
        )
        self.current_finger_target = self.open_target.copy()
        self.step_count = 0
        self.max_block_z = self.initial_block_z
        mujoco.mj_forward(self.model, self.data)

    def _set_finger_target(self, target: np.ndarray) -> None:
        self.current_finger_target[:] = target

    def _update_control(self) -> None:
        error = self.current_finger_target - self.data.qpos[self.finger_qpos]
        velocity = self.data.qvel[self.finger_dofs]
        torque = np.clip(
            FINGER_KP * error - FINGER_KD * velocity,
            -FINGER_MAX_TORQUE,
            FINGER_MAX_TORQUE,
        )
        self.data.ctrl[self.actuator_ids] = torque

    def step(self) -> None:
        if self.step_count % CONTROL_DECIMATION == 0:
            self._update_control()
        mujoco.mj_step(self.model, self.data)
        self.step_count += 1
        self.max_block_z = max(
            self.max_block_z, float(self.data.qpos[self.block_qpos + 2])
        )

    def hand_block_contacts(self) -> int:
        contacts = 0
        for index in range(self.data.ncon):
            contact = self.data.contact[index]
            body1 = int(self.model.geom_bodyid[contact.geom1])
            body2 = int(self.model.geom_bodyid[contact.geom2])
            if self.block_body not in (body1, body2):
                continue
            other = body2 if body1 == self.block_body else body1
            name = mujoco.mj_id2name(
                self.model, mujoco.mjtObj.mjOBJ_BODY, other
            ) or ""
            if name.startswith("right_"):
                contacts += 1
        return contacts

    def run_phase(
        self,
        duration: float,
        *,
        finger_start: np.ndarray,
        finger_end: np.ndarray,
        lift_start: float = 0.0,
        lift_end: float = 0.0,
        viewer=None,
        realtime: bool = False,
    ) -> None:
        steps = round(duration * PHYSICS_HZ)
        sync_interval = max(1, PHYSICS_HZ // 60)
        for index in range(steps):
            blend = smoothstep((index + 1) / steps)
            self._set_finger_target(
                (1.0 - blend) * finger_start + blend * finger_end
            )
            lift = (1.0 - blend) * lift_start + blend * lift_end
            self.data.mocap_pos[self.mocap_id] = (
                self.initial_target_position + np.array((0.0, 0.0, lift))
            )
            self.data.mocap_quat[self.mocap_id] = self.initial_target_quaternion
            self.step()
            if viewer is not None and index % sync_interval == 0:
                viewer.sync()
            if realtime:
                time.sleep(self.model.opt.timestep)

    def execute(self, *, viewer=None, realtime: bool = False) -> dict[str, float | int | bool]:
        self.run_phase(
            0.5,
            finger_start=self.open_target,
            finger_end=self.open_target,
            viewer=viewer,
            realtime=realtime,
        )
        self.run_phase(
            1.5,
            finger_start=self.open_target,
            finger_end=self.closed_target,
            viewer=viewer,
            realtime=realtime,
        )
        self.run_phase(
            1.5,
            finger_start=self.closed_target,
            finger_end=self.closed_target,
            viewer=viewer,
            realtime=realtime,
        )
        contacts_before_lift = self.hand_block_contacts()
        self.run_phase(
            2.0,
            finger_start=self.closed_target,
            finger_end=self.closed_target,
            lift_start=0.0,
            lift_end=0.10,
            viewer=viewer,
            realtime=realtime,
        )
        self.run_phase(
            1.5,
            finger_start=self.closed_target,
            finger_end=self.closed_target,
            lift_start=0.10,
            lift_end=0.10,
            viewer=viewer,
            realtime=realtime,
        )
        final_lift = float(self.data.qpos[self.block_qpos + 2]) - self.initial_block_z
        maximum_lift = self.max_block_z - self.initial_block_z
        result = {
            "success": final_lift >= 0.08,
            "initial_block_z_m": self.initial_block_z,
            "final_block_z_m": float(self.data.qpos[self.block_qpos + 2]),
            "final_lift_m": final_lift,
            "maximum_lift_m": maximum_lift,
            "contacts_before_lift": contacts_before_lift,
            "contacts_final": self.hand_block_contacts(),
        }
        return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--pose", type=Path, default=DEFAULT_POSE)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--realtime", action="store_true")
    args = parser.parse_args()

    simulation = MocapGraspSimulation(args.xml.resolve(), args.pose.resolve())
    print(
        f"physics={PHYSICS_HZ} Hz, control={CONTROL_HZ} Hz, "
        f"finger torque limit={FINGER_MAX_TORQUE:.1f} N·m"
    )
    if args.headless:
        result = simulation.execute(realtime=False)
    else:
        with mujoco.viewer.launch_passive(simulation.model, simulation.data) as viewer:
            result = simulation.execute(viewer=viewer, realtime=args.realtime)
            while viewer.is_running():
                viewer.sync()
                time.sleep(0.02)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    if not result["success"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()

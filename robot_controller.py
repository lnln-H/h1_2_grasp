"""H1_2 控制器。

包含两个相互独立的部分：
1. MuJoCoRightArmIK：在 MuJoCo 中利用雅可比矩阵求右臂逆运动学；
2. NewtonArmController：在 Newton 中用 PD、重力补偿和力矩限幅跟踪关节目标。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

import mujoco
import numpy as np
import warp as wp

from newton.controllers import ControllerJointImpedance


RIGHT_ARM_JOINTS = (
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_pitch_joint",
    "right_elbow_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
)

RIGHT_WRIST_BODY = "right_wrist_yaw_link"
RIGHT_HAND_TCP_OFFSET = np.array([0.08, 0.0, 0.0], dtype=np.float64)


@dataclass(frozen=True)
class IKResult:
    """一次 MuJoCo IK 的输出。"""

    success: bool
    joint_positions: dict[str, float]
    position: np.ndarray
    error_m: float
    iterations: int


class MuJoCoRightArmIK:
    """使用 MuJoCo 正运动学和雅可比矩阵求解右手位置 IK。"""

    def __init__(
        self,
        model_path: str | Path,
        robot_position: tuple[float, float, float],
        *,
        damping: float = 0.05,
        step_size: float = 0.6,
        max_joint_step: float = 0.08,
        tolerance: float = 0.002,
        max_iterations: int = 100,
    ) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        self.damping = damping
        self.step_size = step_size
        self.max_joint_step = max_joint_step
        self.tolerance = tolerance
        self.max_iterations = max_iterations

        # MJCF 使用浮动根关节；IK 时固定到与 Newton 完全相同的世界位姿。
        self.root_joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "floating_base_joint")
        self.root_qpos_adr = int(self.model.jnt_qposadr[self.root_joint_id])
        self.data.qpos[self.root_qpos_adr : self.root_qpos_adr + 3] = np.asarray(robot_position)
        self.data.qpos[self.root_qpos_adr + 3 : self.root_qpos_adr + 7] = (1.0, 0.0, 0.0, 0.0)

        self.body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, RIGHT_WRIST_BODY)
        if self.body_id < 0:
            raise ValueError(f"MuJoCo 模型中不存在刚体：{RIGHT_WRIST_BODY}")

        self.joint_ids = []
        self.qpos_indices = []
        self.dof_indices = []
        self.lower = []
        self.upper = []
        for name in RIGHT_ARM_JOINTS:
            joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint_id < 0:
                raise ValueError(f"MuJoCo 模型中不存在关节：{name}")
            self.joint_ids.append(joint_id)
            self.qpos_indices.append(int(self.model.jnt_qposadr[joint_id]))
            self.dof_indices.append(int(self.model.jnt_dofadr[joint_id]))
            self.lower.append(float(self.model.jnt_range[joint_id, 0]))
            self.upper.append(float(self.model.jnt_range[joint_id, 1]))

        self.qpos_indices = np.asarray(self.qpos_indices, dtype=np.int32)
        self.dof_indices = np.asarray(self.dof_indices, dtype=np.int32)
        self.lower = np.asarray(self.lower, dtype=np.float64)
        self.upper = np.asarray(self.upper, dtype=np.float64)
        mujoco.mj_forward(self.model, self.data)
        self.home = self.data.qpos[self.qpos_indices].copy()

    def _tcp_position(self) -> np.ndarray:
        """计算腕部局部 TCP 在 MuJoCo 世界坐标系中的位置。"""

        rotation = self.data.xmat[self.body_id].reshape(3, 3)
        return self.data.xpos[self.body_id] + rotation @ RIGHT_HAND_TCP_OFFSET

    def solve(self, target_position: np.ndarray, seed: Mapping[str, float] | None = None) -> IKResult:
        """阻尼最小二乘 IK，只更新右臂七个关节。"""

        target = np.asarray(target_position, dtype=np.float64)
        if seed is None:
            self.data.qpos[self.qpos_indices] = self.home
        else:
            self.data.qpos[self.qpos_indices] = [seed[name] for name in RIGHT_ARM_JOINTS]

        jacp = np.zeros((3, self.model.nv), dtype=np.float64)
        identity = np.eye(3, dtype=np.float64)
        error_norm = np.inf

        for iteration in range(1, self.max_iterations + 1):
            mujoco.mj_forward(self.model, self.data)
            tcp = self._tcp_position()
            error = target - tcp
            error_norm = float(np.linalg.norm(error))
            if error_norm <= self.tolerance:
                break

            jacp.fill(0.0)
            # mj_jac 在指定刚体上的世界坐标点计算平移雅可比。
            mujoco.mj_jac(self.model, self.data, jacp, None, tcp, self.body_id)
            jacobian = jacp[:, self.dof_indices]

            # DLS: dq = J^T (J J^T + lambda^2 I)^-1 dx
            lhs = jacobian @ jacobian.T + (self.damping**2) * identity
            dq = jacobian.T @ np.linalg.solve(lhs, error)
            dq = np.clip(self.step_size * dq, -self.max_joint_step, self.max_joint_step)

            q = self.data.qpos[self.qpos_indices] + dq
            self.data.qpos[self.qpos_indices] = np.clip(q, self.lower, self.upper)

        mujoco.mj_forward(self.model, self.data)
        final_position = self._tcp_position().copy()
        error_norm = float(np.linalg.norm(target - final_position))
        joint_positions = {
            name: float(self.data.qpos[qpos_index])
            for name, qpos_index in zip(RIGHT_ARM_JOINTS, self.qpos_indices, strict=True)
        }
        return IKResult(
            success=error_norm <= self.tolerance,
            joint_positions=joint_positions,
            position=final_position,
            error_m=error_norm,
            iterations=iteration,
        )


@wp.kernel
def _clamp_joint_effort(
    joint_f: wp.array[wp.float32],
    joint_indices: wp.array[wp.int32],
    effort_limits: wp.array[wp.float32],
):
    """在 GPU/CPU 上原位限制七个右臂关节力矩。"""

    compact_index = wp.tid()
    model_index = joint_indices[compact_index]
    limit = effort_limits[compact_index]
    joint_f[model_index] = wp.clamp(joint_f[model_index], -limit, limit)


class NewtonArmController:
    """Newton 侧的低刚度 PD、重力补偿和关节轨迹插值。"""

    def __init__(self, model, control, state, *, kp: float = 25.0, kd: float = 10.0) -> None:
        self.model = model
        self.control = control
        self.controller = ControllerJointImpedance(
            model,
            articulations="h1_5",
            joints=list(RIGHT_ARM_JOINTS),
            stiffness=kp,
            damping=kd,
            use_gravity_compensation=True,
            use_coriolis_compensation=False,
            use_inertia_decoupling=True,
        )
        self.inputs = self.controller.input()
        self.outputs = self.controller.output()
        self.outputs.joint_f = control.joint_f[self.controller.qd_start]
        self.inputs.joint_q = state.joint_q
        self.inputs.joint_qd = state.joint_qd

        self.q_indices = self.controller.q_start.numpy()
        model_joint_names = [label.split("/")[-1] for label in model.joint_label]
        model_joint_q_start = model.joint_q_start.numpy()
        self.compact_index_by_name = {}
        for compact_index, q_index in enumerate(self.q_indices):
            joint_index = next(i for i, start in enumerate(model_joint_q_start[:-1]) if start == q_index)
            self.compact_index_by_name[model_joint_names[joint_index]] = compact_index

        current = state.joint_q.numpy()[self.q_indices].astype(np.float32)
        self.start_q = current.copy()
        self.goal_q = current.copy()
        self.inputs.joint_q_des.assign(current)

        # 低惯量腕部的力矩上限明显低于肩部，避免瞬时数值发散。
        self.effort_limits = wp.array(
            [10.0, 10.0, 6.0, 6.0, 3.0, 2.0, 2.0], dtype=wp.float32, device=model.device
        )

    def set_goal(self, joint_positions: Mapping[str, float], current_joint_q: np.ndarray) -> None:
        """按关节名接收 MuJoCo IK 结果，映射成 Newton 的紧凑目标向量。"""

        self.start_q = current_joint_q[self.q_indices].astype(np.float32).copy()
        self.goal_q = self.start_q.copy()
        for name, value in joint_positions.items():
            self.goal_q[self.compact_index_by_name[name]] = value

    def update(self, phase: float, dt: float) -> None:
        """更新平滑关节命令并计算当前帧的控制力矩。"""

        s = float(np.clip(phase, 0.0, 1.0))
        blend = s * s * (3.0 - 2.0 * s)
        q_des = (1.0 - blend) * self.start_q + blend * self.goal_q
        self.inputs.joint_q_des.assign(q_des.astype(np.float32))

        self.controller.step(inputs=self.inputs, outputs=self.outputs, dt=dt)
        wp.launch(
            _clamp_joint_effort,
            dim=len(RIGHT_ARM_JOINTS),
            inputs=[self.control.joint_f, self.controller.qd_start, self.effort_limits],
            device=self.model.device,
        )

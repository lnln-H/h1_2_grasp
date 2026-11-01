"""Newton impedance control, gravity compensation, and torque limits."""

from __future__ import annotations

from typing import Mapping

import numpy as np
import warp as wp
from newton.controllers import ControllerJointImpedance

from .ftp_constants import RIGHT_ARM_JOINTS


@wp.kernel
def _clamp_joint_effort(
    joint_f: wp.array[wp.float32],
    joint_indices: wp.array[wp.int32],
    effort_limits: wp.array[wp.float32],
):
    """在 GPU/CPU 上原位限制所选手臂关节力矩。"""

    compact_index = wp.tid()
    model_index = joint_indices[compact_index]
    limit = effort_limits[compact_index]
    joint_f[model_index] = wp.clamp(joint_f[model_index], -limit, limit)


class NewtonArmController:
    """Newton 侧的低刚度 PD、重力补偿和关节轨迹插值。"""

    def __init__(
        self,
        model,
        control,
        state,
        *,
        kp: float = 100.0,
        kd: float = 25.0,
        joint_names: tuple[str, ...] = RIGHT_ARM_JOINTS,
        use_inertia_decoupling: bool = True,
    ) -> None:
        self.model = model
        self.control = control
        self.joint_names = tuple(joint_names)
        self.gravity_compensation_enabled = True
        self.controller = ControllerJointImpedance(
            model,
            # FTP 场景名称不同，不依赖固定 articulation 名称，直接按关节名选取。
            articulations=None,
            joints=list(self.joint_names),
            stiffness=kp,
            damping=kd,
            # 每个控制周期由 Newton 逆动力学计算 g(q)，并显式叠加到所选手臂力矩。
            use_gravity_compensation=self.gravity_compensation_enabled,
            use_coriolis_compensation=False,
            use_inertia_decoupling=use_inertia_decoupling,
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

        # 直接使用 MJCF 中每个执行器的 actuatorfrcrange。旧的手写限幅会把
        # 重力前馈和 PD 力矩一起过早截断，造成“已经开启补偿但手臂仍下坠”。
        model_effort_limits = model.joint_effort_limit.numpy()[self.controller.qd_start.numpy()]
        if np.any(~np.isfinite(model_effort_limits)) or np.any(model_effort_limits <= 0.0):
            raise ValueError("MJCF 必须为每个受控手臂关节提供有效的 actuatorfrcrange")
        self.effort_limits = wp.array(
            model_effort_limits.astype(np.float32),
            dtype=wp.float32,
            device=model.device,
        )

    def set_goal(self, joint_positions: Mapping[str, float], current_joint_q: np.ndarray) -> None:
        """按关节名接收 MuJoCo IK 结果，映射成 Newton 的紧凑目标向量。"""

        self.start_q = current_joint_q[self.q_indices].astype(np.float32).copy()
        self.goal_q = self.start_q.copy()
        for name, value in joint_positions.items():
            self.goal_q[self.compact_index_by_name[name]] = value

    def sync_state(self, state) -> None:
        """绑定 Newton 当前状态，避免 state_0/state_1 交换后读取旧缓冲区。"""

        self.inputs.joint_q = state.joint_q
        self.inputs.joint_qd = state.joint_qd

    def update(self, phase: float, dt: float) -> None:
        """更新平滑关节命令并计算当前帧的控制力矩。"""

        s = float(np.clip(phase, 0.0, 1.0))
        blend = s * s * (3.0 - 2.0 * s)
        q_des = (1.0 - blend) * self.start_q + blend * self.goal_q
        self.inputs.joint_q_des.assign(q_des.astype(np.float32))

        self.controller.step(inputs=self.inputs, outputs=self.outputs, dt=dt)
        wp.launch(
            _clamp_joint_effort,
            dim=len(self.joint_names),
            inputs=[self.control.joint_f, self.controller.qd_start, self.effort_limits],
            device=self.model.device,
        )

    def gravity_compensation_torque(self) -> np.ndarray:
        """返回最近一次控制更新计算出的所选关节重力补偿力矩。"""

        gravity = self.controller._gravity_flat  # Newton 当前版本尚未提供公开只读端口。
        if gravity is None:
            return np.zeros(len(self.joint_names), dtype=np.float32)
        return gravity.numpy()[self.controller.qd_start.numpy()].copy()

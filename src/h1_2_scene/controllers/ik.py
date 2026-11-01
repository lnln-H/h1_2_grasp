"""MuJoCo 6D right-arm inverse kinematics; independent of Newton."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

import mujoco
import numpy as np

from .ftp_constants import RIGHT_ARM_JOINTS, RIGHT_HAND_TCP_OFFSET, RIGHT_WRIST_BODY


@dataclass(frozen=True)
class IKResult:
    """一次 MuJoCo IK 的输出。"""

    success: bool
    joint_positions: dict[str, float]
    position: np.ndarray
    error_m: float
    orientation_error_rad: float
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
        max_iterations: int = 160,
    ) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        self.damping = damping
        self.step_size = step_size
        self.max_joint_step = max_joint_step
        self.tolerance = tolerance
        self.max_iterations = max_iterations

        # IK 时把机器人固定到与 Newton 完全相同的世界位姿。模型既支持
        # floating-base 版本，也支持当前场景使用的固定根节点版本。
        self.root_joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "floating_base_joint")
        if self.root_joint_id >= 0:
            self.root_qpos_adr = int(self.model.jnt_qposadr[self.root_joint_id])
            self.data.qpos[self.root_qpos_adr : self.root_qpos_adr + 3] = np.asarray(robot_position)
            self.data.qpos[self.root_qpos_adr + 3 : self.root_qpos_adr + 7] = (1.0, 0.0, 0.0, 0.0)
        else:
            self.root_qpos_adr = None
            pelvis_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "pelvis")
            if pelvis_id < 0:
                raise ValueError("MuJoCo 模型中既没有 floating_base_joint，也没有 pelvis 刚体")
            self.model.body_pos[pelvis_id] = np.asarray(robot_position)
            self.model.body_quat[pelvis_id] = (1.0, 0.0, 0.0, 0.0)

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

    @staticmethod
    def _quat_multiply(left: np.ndarray, right: np.ndarray) -> np.ndarray:
        """Multiply two MuJoCo-order quaternions (w, x, y, z)."""

        lw, lx, ly, lz = left
        rw, rx, ry, rz = right
        return np.array(
            (
                lw * rw - lx * rx - ly * ry - lz * rz,
                lw * rx + lx * rw + ly * rz - lz * ry,
                lw * ry - lx * rz + ly * rw + lz * rx,
                lw * rz + lx * ry - ly * rx + lz * rw,
            ),
            dtype=np.float64,
        )

    def _orientation_error(self, target_quaternion_wxyz: np.ndarray) -> np.ndarray:
        """Return the shortest world-frame rotation vector from current to target."""

        current = self.data.xquat[self.body_id]
        conjugate = np.array((current[0], -current[1], -current[2], -current[3]))
        error_quaternion = self._quat_multiply(target_quaternion_wxyz, conjugate)
        if error_quaternion[0] < 0.0:
            error_quaternion = -error_quaternion
        vector_norm = float(np.linalg.norm(error_quaternion[1:]))
        if vector_norm < 1.0e-9:
            return np.zeros(3, dtype=np.float64)
        angle = 2.0 * np.arctan2(vector_norm, np.clip(error_quaternion[0], -1.0, 1.0))
        return error_quaternion[1:] * (angle / vector_norm)

    def solve(
        self,
        target_position: np.ndarray,
        seed: Mapping[str, float] | None = None,
        fixed_joint_values: Mapping[str, float] | None = None,
        target_quaternion_wxyz: np.ndarray | None = None,
        orientation_tolerance: float = np.deg2rad(3.0),
        orientation_weight: float = 0.35,
    ) -> IKResult:
        """阻尼最小二乘 IK，可同时约束 TCP 位置和掌心姿态。"""

        target = np.asarray(target_position, dtype=np.float64)
        target_quaternion = None
        if target_quaternion_wxyz is not None:
            target_quaternion = np.asarray(target_quaternion_wxyz, dtype=np.float64)
            norm = float(np.linalg.norm(target_quaternion))
            if norm < 1.0e-9:
                raise ValueError("目标四元数不能为零")
            target_quaternion /= norm
        if seed is None:
            self.data.qpos[self.qpos_indices] = self.home
        else:
            self.data.qpos[self.qpos_indices] = [seed[name] for name in RIGHT_ARM_JOINTS]

        fixed_joint_values = fixed_joint_values or {}
        fixed_local_indices = np.asarray(
            [index for index, name in enumerate(RIGHT_ARM_JOINTS) if name in fixed_joint_values],
            dtype=np.int32,
        )
        free_local_indices = np.asarray(
            [index for index, name in enumerate(RIGHT_ARM_JOINTS) if name not in fixed_joint_values],
            dtype=np.int32,
        )
        for name, value in fixed_joint_values.items():
            if name not in RIGHT_ARM_JOINTS:
                raise ValueError(f"固定关节不属于右臂：{name}")
            local_index = RIGHT_ARM_JOINTS.index(name)
            self.data.qpos[self.qpos_indices[local_index]] = float(value)

        jacp = np.zeros((3, self.model.nv), dtype=np.float64)
        jacr = np.zeros((3, self.model.nv), dtype=np.float64)
        error_norm = np.inf
        orientation_error_norm = 0.0

        for iteration in range(1, self.max_iterations + 1):
            mujoco.mj_forward(self.model, self.data)
            tcp = self._tcp_position()
            error = target - tcp
            error_norm = float(np.linalg.norm(error))
            orientation_error = (
                self._orientation_error(target_quaternion)
                if target_quaternion is not None
                else np.zeros(3, dtype=np.float64)
            )
            orientation_error_norm = float(np.linalg.norm(orientation_error))
            if error_norm <= self.tolerance and orientation_error_norm <= orientation_tolerance:
                break

            jacp.fill(0.0)
            jacr.fill(0.0)
            # 平移和转动雅可比都在世界坐标系中，与上面的误差向量一致。
            mujoco.mj_jac(self.model, self.data, jacp, jacr, tcp, self.body_id)
            position_jacobian = jacp[:, self.dof_indices[free_local_indices]]
            if target_quaternion is None:
                jacobian = position_jacobian
                task_error = error
            else:
                rotation_jacobian = jacr[:, self.dof_indices[free_local_indices]]
                jacobian = np.vstack((position_jacobian, orientation_weight * rotation_jacobian))
                task_error = np.concatenate((error, orientation_weight * orientation_error))

            # DLS: dq = J^T (J J^T + lambda^2 I)^-1 dx
            identity = np.eye(jacobian.shape[0], dtype=np.float64)
            lhs = jacobian @ jacobian.T + (self.damping**2) * identity
            dq = jacobian.T @ np.linalg.solve(lhs, task_error)
            dq = np.clip(self.step_size * dq, -self.max_joint_step, self.max_joint_step)

            q = self.data.qpos[self.qpos_indices].copy()
            q[free_local_indices] = np.clip(
                q[free_local_indices] + dq,
                self.lower[free_local_indices],
                self.upper[free_local_indices],
            )
            for local_index in fixed_local_indices:
                q[local_index] = float(fixed_joint_values[RIGHT_ARM_JOINTS[local_index]])
            self.data.qpos[self.qpos_indices] = q

        mujoco.mj_forward(self.model, self.data)
        final_position = self._tcp_position().copy()
        error_norm = float(np.linalg.norm(target - final_position))
        orientation_error_norm = (
            float(np.linalg.norm(self._orientation_error(target_quaternion))) if target_quaternion is not None else 0.0
        )
        joint_positions = {
            name: float(self.data.qpos[qpos_index])
            for name, qpos_index in zip(RIGHT_ARM_JOINTS, self.qpos_indices, strict=True)
        }
        return IKResult(
            success=error_norm <= self.tolerance and orientation_error_norm <= orientation_tolerance,
            joint_positions=joint_positions,
            position=final_position,
            error_m=error_norm,
            orientation_error_rad=orientation_error_norm,
            iterations=iteration,
        )

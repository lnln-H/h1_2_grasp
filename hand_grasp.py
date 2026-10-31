"""MuJoCo grasp editor state, finger IK, contacts, and portable JSON poses.

All poses use meters and wxyz quaternions. This module does not create a window.
"""

from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent


def quat_matrix(quat):
    matrix = np.empty(9)
    mujoco.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


def rpy_quat(rpy):
    """Intrinsic XYZ roll/pitch/yaw: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = np.asarray(rpy) / 2
    cr, cp, cy = np.cos([r, p, y])
    sr, sp, sy = np.sin([r, p, y])
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def quat_rpy(quat):
    m = quat_matrix(quat)
    return np.array([np.arctan2(m[2, 1], m[2, 2]), np.arcsin(np.clip(-m[2, 0], -1, 1)),
                     np.arctan2(m[1, 0], m[0, 0])])


class GraspEditor:
    CLOSE_DELTA = 0.1  # radians, positive flexion for both mirrored hands
    CLOSE_TIME = 1.5
    LIFT_TIME = 2.0
    HOLD_TIME = 1.0
    LIFT_HEIGHT = 0.10
    MIN_BLOCK_LIFT = 0.05
    MAX_FOLLOW_ERROR = 0.03
    REQUIRED_HOLD = 0.5

    def __init__(self, side="right"):
        self.side = side
        self.prefix = "R" if side == "right" else "L"
        scene_path = ROOT / f"assets/hand_grasp/{side}_scene.xml"
        self.model = mujoco.MjModel.from_xml_path(str(scene_path))
        self.data = mujoco.MjData(self.model)
        self.hand_id = self.model.body(f"{self.prefix}_hand_base_link").id
        self.mocap_id = int(self.model.body_mocapid[self.model.body("hand_target").id])
        self.base_adr = int(self.model.jnt_qposadr[self.model.joint("hand_root_free").id])
        self.block_id = self.model.body("block").id
        self.block_adr = int(self.model.jnt_qposadr[self.model.joint("block_free").id])
        self.joint_ids = self.model.actuator_trnid[:, 0].copy()
        self.qadr = self.model.jnt_qposadr[self.joint_ids]
        self.limits = self.model.jnt_range[self.joint_ids].copy()
        self.joint_names = [self.model.joint(int(j)).name for j in self.joint_ids]
        self.thumb_yaw = self.joint_names.index(f"{self.prefix}_thumb_proximal_yaw_joint")
        self.all_joint_ids = np.array([j for j in range(self.model.njnt)
                                       if self.model.joint(j).name.startswith(self.prefix + "_")])
        self.all_qadr = self.model.jnt_qposadr[self.all_joint_ids]
        self.all_joint_names = [self.model.joint(int(j)).name for j in self.all_joint_ids]
        # dq_full = coupling @ dq_active. Include follower contributions in IK.
        self.coupling = np.zeros((self.model.nv, self.model.nu))
        self.coupling[self.model.jnt_dofadr[self.joint_ids], np.arange(self.model.nu)] = 1
        self.mimics = []
        for eq in range(self.model.neq):
            if self.model.eq_type[eq] != mujoco.mjtEq.mjEQ_JOINT:
                continue
            slave, master = int(self.model.eq_obj1id[eq]), int(self.model.eq_obj2id[eq])
            offset, ratio = self.model.eq_data[eq, :2]
            self.mimics.append((slave, master, float(ratio), float(offset)))
            self.coupling[self.model.jnt_dofadr[slave]] = ratio * self.coupling[self.model.jnt_dofadr[master]]
        self.reset()

    @property
    def position(self):
        return self.data.mocap_pos[self.mocap_id]

    @property
    def quaternion(self):
        return self.data.mocap_quat[self.mocap_id]

    def reset(self):
        self.simulating = False
        self.grasp_phase = "edit"
        self.grasp_result = None
        self._step_remainder = 0.0
        mujoco.mj_resetData(self.model, self.data)
        self.data.ctrl[:] = np.clip(0, self.limits[:, 0], self.limits[:, 1])
        self.refresh()
        self.prepared_pose = self.pose()

    def refresh(self):
        if not self.simulating:
            self.data.qpos[self.base_adr:self.base_adr + 3] = self.position
            self.data.qpos[self.base_adr + 3:self.base_adr + 7] = self.quaternion
            self.data.qpos[self.qadr] = self.data.ctrl
            for slave, master, ratio, offset in self.mimics:
                self.data.qpos[self.model.jnt_qposadr[slave]] = (
                    offset + ratio * self.data.qpos[self.model.jnt_qposadr[master]])
            self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)

    def set_joint(self, index, angle):
        if self.simulating:
            raise ValueError("Pause physics before editing the hand")
        self.data.ctrl[index] = np.clip(angle, *self.limits[index])
        self.refresh()

    def set_simulating(self, enabled):
        if enabled == self.simulating:
            return
        if not enabled:
            result = self.grasp_result
            self._restore_pose(self.prepared_pose)
            self.grasp_result = result
            return
        self.refresh()
        self.prepared_pose = self.pose()
        self.simulating = True
        self._step_remainder = 0.0

    def start_grasp_test(self):
        """Close from measured angles with XML PD servos, then lift and hold."""
        if self.simulating:
            raise ValueError("Pause physics before starting another grasp test")
        self.set_simulating(True)
        self._grasp_start_time = float(self.data.time)
        self._grasp_start_pos = self.position.copy()
        self._grasp_start_quat = self.quaternion.copy()
        self._block_start_z = float(self.data.xpos[self.block_id, 2])
        self._lift_block_offset = None
        self._stable_hold = 0.0
        current = self.data.qpos[self.qadr].copy()
        self._grasp_target = np.clip(current + self.CLOSE_DELTA, self.limits[:, 0], self.limits[:, 1])
        self._grasp_target[self.thumb_yaw] = current[self.thumb_yaw]
        self.data.ctrl[:] = self._grasp_target
        self.grasp_phase = "closing"
        self.grasp_result = None
        # Keep qpos at the manually prepared posture; only the PD targets change.

    def _drive_grasp(self):
        elapsed = float(self.data.time) - self._grasp_start_time
        self.data.ctrl[:] = self._grasp_target
        self.quaternion[:] = self._grasp_start_quat
        self.position[:] = self._grasp_start_pos
        if elapsed < self.CLOSE_TIME:
            self.grasp_phase = "closing"
            return
        if self._lift_block_offset is None:
            self._lift_block_offset = self.data.xpos[self.block_id] - self.data.xpos[self.hand_id]
        fraction = np.clip((elapsed - self.CLOSE_TIME) / self.LIFT_TIME, 0, 1)
        self.position[2] += self.LIFT_HEIGHT * fraction * fraction * (3 - 2 * fraction)
        self.grasp_phase = "lifting" if elapsed < self.CLOSE_TIME + self.LIFT_TIME else "holding"

    def grasp_measurements(self):
        """Check actual lift and load-bearing contacts, excluding floor support."""
        force = np.zeros(6)
        hand_force = 0.0
        floor_support = False
        for i, contact, other in self._block_contacts():
            mujoco.mj_contactForce(self.model, self.data, i, force)
            normal_force = max(0.0, float(force[0]))
            if other == 0 and normal_force > 0.05:
                floor_support = True
            elif other == self.hand_id or self.finger_chain(other):
                hand_force += normal_force
        offset = self.data.xpos[self.block_id] - self.data.xpos[self.hand_id]
        return {
            "block_lift_m": float(self.data.xpos[self.block_id, 2]) - self._block_start_z,
            "hand_lift_m": float(self.data.xpos[self.hand_id, 2] - self._grasp_start_pos[2]),
            "follow_error_m": float(np.linalg.norm(offset - self._lift_block_offset))
                if self._lift_block_offset is not None else 0.0,
            "hand_normal_force_n": hand_force,
            "floor_support": floor_support,
        }

    def _check_grasp(self):
        if self.grasp_phase != "holding":
            return
        metrics = self.grasp_measurements()
        supported = (metrics["block_lift_m"] >= self.MIN_BLOCK_LIFT
                     and metrics["follow_error_m"] <= self.MAX_FOLLOW_ERROR
                     and metrics["hand_normal_force_n"] > 0.05 and not metrics["floor_support"])
        self._stable_hold = self._stable_hold + self.model.opt.timestep if supported else 0.0
        elapsed = float(self.data.time) - self._grasp_start_time
        if elapsed + 1e-9 < self.CLOSE_TIME + self.LIFT_TIME + self.HOLD_TIME:
            return
        self.grasp_result = {
            "success": self._stable_hold + 1e-9 >= self.REQUIRED_HOLD,
            "stable_hold_s": self._stable_hold,
            "elapsed_s": elapsed,
            "close_delta_rad": self.CLOSE_DELTA,
            "joint_targets": dict(zip(self.joint_names, self._grasp_target.tolist())),
            **metrics,
        }
        self.grasp_phase = "done"

    def tick(self, seconds):
        if self.simulating:
            self._step_remainder += seconds
            steps = int((self._step_remainder + 1e-12) / self.model.opt.timestep)
            self._step_remainder -= steps * self.model.opt.timestep
            for _ in range(steps):
                testing = self.grasp_phase in ("closing", "lifting", "holding")
                if testing:
                    self._drive_grasp()
                mujoco.mj_step(self.model, self.data)
                if testing:
                    mujoco.mj_forward(self.model, self.data)
                    self._check_grasp()
            mujoco.mj_forward(self.model, self.data)
        else:
            self.refresh()

    def finger_chain(self, body_id):
        chain = []
        while body_id > 0 and body_id != self.hand_id:
            for i, jid in enumerate(self.joint_ids):
                if self.model.jnt_bodyid[jid] == body_id:
                    chain.append(i)
            body_id = int(self.model.body_parentid[body_id])
        return chain if body_id == self.hand_id else []

    def drag_finger(self, body_id, local_point, target):
        """Damped least-squares point IK, restricted to the selected finger chain.

        Editing only: simulating contacts should not be bypassed by kinematic IK.
        """
        if self.simulating:
            return
        chain = self.finger_chain(body_id)
        if not chain:
            return
        jac = np.zeros((3, self.model.nv))
        for _ in range(12):
            point = self.data.xpos[body_id] + self.data.xmat[body_id].reshape(3, 3) @ local_point
            error = np.asarray(target) - point
            if np.linalg.norm(error) < 0.0002:
                break
            mujoco.mj_jac(self.model, self.data, jac, None, point, body_id)
            j = jac @ self.coupling[:, chain]
            delta = j.T @ np.linalg.solve(j @ j.T + 0.00003 * np.eye(3), error)
            self.data.ctrl[chain] = np.clip(self.data.ctrl[chain] + np.clip(delta, -0.12, 0.12),
                                            self.limits[chain, 0], self.limits[chain, 1])
            self.refresh()

    def _block_contacts(self):
        for i, contact in enumerate(self.data.contact):
            bodies = self.model.geom_bodyid[[contact.geom1, contact.geom2]]
            if self.block_id in bodies:
                other = int(bodies[0] if bodies[1] == self.block_id else bodies[1])
                yield i, contact, other

    def contacts(self):
        return [{"body": self.model.body(other).name, "distance_m": float(contact.dist)}
                for _, contact, other in self._block_contacts()
                if other == self.hand_id or self.finger_chain(other)]

    def pose(self):
        hand_pos = self.data.xpos[self.hand_id]
        hand_quat = self.data.xquat[self.hand_id]
        block_pos = self.data.xpos[self.block_id]
        block_quat = self.data.xquat[self.block_id]
        inverse = block_quat * [1, -1, -1, -1]
        relative_quat = np.empty(4)
        mujoco.mju_mulQuat(relative_quat, inverse, hand_quat)
        return {
            "version": 2, "side": self.side, "units": "m,rad", "quaternion_order": "wxyz",
            "hand_frame": f"{self.prefix}_hand_base_link",
            "hand_world": {"position": hand_pos.tolist(), "quaternion": hand_quat.tolist()},
            "hand_in_block": {"position": (quat_matrix(block_quat).T @ (hand_pos - block_pos)).tolist(),
                              "quaternion": relative_quat.tolist()},
            "block_world": {"position": block_pos.tolist(), "quaternion": block_quat.tolist()},
            "block_size_m": [0.1, 0.05, 0.05],
            "joints": dict(zip(self.joint_names, self.data.qpos[self.qadr].tolist())),
            "all_joints": dict(zip(self.all_joint_names, self.data.qpos[self.all_qadr].tolist())),
            "joint_targets": dict(zip(self.joint_names, self.data.ctrl.tolist())),
            "contacts": self.contacts(),
            "grasp_test": self.grasp_result,
        }

    def save(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        if not self.simulating:
            self.prepared_pose = self.pose()
        path.write_text(json.dumps(self.prepared_pose, indent=2) + "\n")

    def load(self, path):
        self._restore_pose(json.loads(Path(path).read_text()))

    def _restore_pose(self, pose):
        if pose.get("version") not in (1, 2) or pose.get("side") != self.side:
            raise ValueError("Pose version or hand side does not match this scene")
        if pose.get("quaternion_order") != "wxyz" or pose.get("units") != "m,rad":
            raise ValueError("Expected meters, radians, and wxyz quaternions")
        expected_names = self.all_joint_names if pose["version"] == 1 else self.joint_names
        if set(pose["joints"]) != set(expected_names):
            raise ValueError(f"Pose must contain {len(expected_names)} joint angles for version {pose['version']}")

        def transform(key):
            p = np.asarray(pose[key]["position"], dtype=float)
            q = np.asarray(pose[key]["quaternion"], dtype=float)
            if p.shape != (3,) or q.shape != (4,) or not np.all(np.isfinite(np.r_[p, q])):
                raise ValueError(f"Invalid transform: {key}")
            if np.linalg.norm(q) < 1e-8:
                raise ValueError(f"Zero quaternion: {key}")
            return p, q / np.linalg.norm(q)

        hand_pos, hand_quat = transform("hand_world")
        block_pos, block_quat = transform("block_world")
        joints = np.array([pose["joints"][name] for name in self.joint_names], dtype=float)
        if not np.all(np.isfinite(joints)):
            raise ValueError("Joint angles must be finite")
        self.reset()
        self.position[:] = hand_pos
        self.quaternion[:] = hand_quat
        self.data.qpos[self.block_adr:self.block_adr + 7] = np.r_[block_pos, block_quat]
        self.data.ctrl[:] = np.clip(joints, self.limits[:, 0], self.limits[:, 1])
        self.refresh()
        self.prepared_pose = self.pose()

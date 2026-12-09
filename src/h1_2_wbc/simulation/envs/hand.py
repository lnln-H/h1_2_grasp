"""Editable single-hand MuJoCo environment and pose persistence."""

from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np

from h1_2_wbc.models import MODEL_ID
from h1_2_wbc.paths import ASSET_DIR
from h1_2_wbc.objects import load_object
from h1_2_wbc.poses import quaternion_multiply
from h1_2_wbc.transforms import quat_matrix


def migrated_pose_path(path):
    """Find a new filename without overwriting an existing pose or symlink."""
    path = Path(path)
    candidate = path.with_name(f"{path.stem}_migrated{path.suffix}")
    counter = 2
    while candidate.exists() or candidate.is_symlink():
        candidate = path.with_name(f"{path.stem}_migrated_{counter}{path.suffix}")
        counter += 1
    return candidate


class HandEnvironment:
    def __init__(self, side="right", *, object_asset="grasp_block", block_size_m=None):
        self.side = side
        if side not in ("left", "right"):
            raise ValueError("Hand side must be left or right")
        self.prefix = side
        self.object_spec = load_object(object_asset)
        if block_size_m is not None:
            # Compatibility for callers carrying recorded dimensions: never an independent override.
            self.object_spec.require_size(block_size_m, "block_size_m; choose object_asset for another size")
        scene_path = ASSET_DIR / f"hand_grasp/{side}_scene.xml"
        spec = mujoco.MjSpec.from_file(str(scene_path))
        geom = spec.geom("block_collision")
        geom.size[:] = self.object_spec.half_extents_m
        geom.mass = self.object_spec.mass_kg
        geom.friction[:] = self.object_spec.friction
        geom.rgba[:] = self.object_spec.rgba
        spec.body("block").pos[2] = self.object_spec.half_extents_m[2]
        self.spec = spec
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.hand_id = self.model.body(f"{self.prefix}_base_link").id
        self.mocap_id = int(self.model.body_mocapid[self.model.body("hand_target").id])
        self.base_adr = int(self.model.jnt_qposadr[self.model.joint("hand_root_free").id])
        self.block_id = self.model.body("block").id
        self.block_size = 2 * self.model.geom("block_collision").size.copy()
        self.block_adr = int(self.model.jnt_qposadr[self.model.joint("block_free").id])
        self.joint_ids = self.model.actuator_trnid[:, 0].copy()
        self.qadr = self.model.jnt_qposadr[self.joint_ids]
        self.limits = self.model.jnt_range[self.joint_ids].copy()
        self.joint_names = [self.model.joint(int(j)).name for j in self.joint_ids]
        self.thumb_yaw = self.joint_names.index(f"{self.prefix}_thumb_1_joint")
        self.all_joint_ids = np.array(
            [j for j in range(self.model.njnt) if self.model.joint(j).name.startswith(self.prefix + "_")]
        )
        self.all_qadr = self.model.jnt_qposadr[self.all_joint_ids]
        self.all_joint_names = [self.model.joint(int(j)).name for j in self.all_joint_ids]
        self.targets = np.zeros(self.model.nu)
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
        self._saved_closing_delta = None
        self.grasp_result = None
        self._step_remainder = 0.0
        mujoco.mj_resetData(self.model, self.data)
        self.data.ctrl[:] = 0
        self.targets[:] = np.clip(0, self.limits[:, 0], self.limits[:, 1])
        self.refresh()
        self.prepared_pose = self.pose()

    def refresh(self):
        if not self.simulating:
            self.data.qpos[self.base_adr : self.base_adr + 3] = self.position
            self.data.qpos[self.base_adr + 3 : self.base_adr + 7] = self.quaternion
            self.data.qpos[self.qadr] = self.targets
            for slave, master, ratio, offset in self.mimics:
                self.data.qpos[self.model.jnt_qposadr[slave]] = (
                    offset + ratio * self.data.qpos[self.model.jnt_qposadr[master]]
                )
            self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)

    def set_joint(self, index, angle):
        if self.simulating:
            raise ValueError("Pause physics before editing the hand")
        self.targets[index] = np.clip(angle, *self.limits[index])
        self.refresh()

    def step_physics(self, torques):
        """Advance one physics step with force-limited motor commands."""
        self.data.ctrl[:] = torques
        mujoco.mj_step(self.model, self.data)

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

    def finger_chain(self, body_id):
        chain = []
        while body_id > 0 and body_id != self.hand_id:
            for i, jid in enumerate(self.joint_ids):
                if self.model.jnt_bodyid[jid] == body_id:
                    chain.append(i)
            body_id = int(self.model.body_parentid[body_id])
        return chain if body_id == self.hand_id else []

    def _block_contacts(self):
        for i, contact in enumerate(self.data.contact):
            bodies = self.model.geom_bodyid[[contact.geom1, contact.geom2]]
            if self.block_id in bodies:
                other = int(bodies[0] if bodies[1] == self.block_id else bodies[1])
                yield i, contact, other

    def contacts(self):
        return [
            {"body": self.model.body(other).name, "distance_m": float(contact.dist)}
            for _, contact, other in self._block_contacts()
            if other == self.hand_id or self.finger_chain(other)
        ]

    def hand_in_block(self):
        """Hand base transform in the current block frame, in meters and wxyz."""
        hand_pos = self.data.xpos[self.hand_id]
        hand_quat = self.data.xquat[self.hand_id]
        block_pos = self.data.xpos[self.block_id]
        block_quat = self.data.xquat[self.block_id]
        inverse = block_quat * [1, -1, -1, -1]
        return (
            quat_matrix(block_quat).T @ (hand_pos - block_pos),
            quaternion_multiply(inverse, hand_quat),
        )

    def pose(self):
        hand_pos = self.data.xpos[self.hand_id]
        hand_quat = self.data.xquat[self.hand_id]
        block_pos = self.data.xpos[self.block_id]
        block_quat = self.data.xquat[self.block_id]
        inverse = block_quat * [1, -1, -1, -1]
        relative_pos, relative_quat = self.hand_in_block()
        sensor = self.model.body(f"{self.prefix}_palm_force_sensor").id
        wrist_pos = self.data.xpos[sensor]
        wrist_quat = self.data.xquat[sensor]
        wrist_relative_quat = quaternion_multiply(inverse, wrist_quat)
        current = self.data.qpos[self.qadr].copy()
        close_delta = float(self.settings.task.close_delta) if hasattr(self, "settings") else 0.1
        delta = self._saved_closing_delta
        if delta is None:
            delta = np.full_like(current, close_delta)
            delta[self.thumb_yaw] = 0.0
        closed = np.clip(current + delta, self.limits[:, 0], self.limits[:, 1])
        return {
            "version": 3,
            "model": MODEL_ID,
            "side": self.side,
            "units": "m,rad",
            "quaternion_order": "wxyz",
            "hand_frame": f"{self.prefix}_base_link",
            "hand_world": {"position": hand_pos.tolist(), "quaternion": hand_quat.tolist()},
            "hand_in_block": {
                "position": relative_pos.tolist(),
                "quaternion": relative_quat.tolist(),
            },
            "wrist_in_object": {
                "position_m": (quat_matrix(block_quat).T @ (wrist_pos - block_pos)).tolist(),
                "quaternion_wxyz": wrist_relative_quat.tolist(),
            },
            "finger_targets": {
                "open": dict(zip(self.joint_names, current.tolist())),
                "closed": dict(zip(self.joint_names, closed.tolist())),
            },
            "block_world": {"position": block_pos.tolist(), "quaternion": block_quat.tolist()},
            "object_asset": self.object_spec.asset_id,
            "block_size_m": self.block_size.tolist(),
            "joints": dict(zip(self.joint_names, self.data.qpos[self.qadr].tolist())),
            "all_joints": dict(zip(self.all_joint_names, self.data.qpos[self.all_qadr].tolist())),
            "joint_targets": dict(zip(self.joint_names, self.targets.tolist())),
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
        """Load a pose and return whether its object dimensions were migrated."""
        return self._restore_pose(json.loads(Path(path).read_text()))

    def _restore_pose(self, pose):
        if pose.get("version") != 3 or pose.get("model") != MODEL_ID or pose.get("side") != self.side:
            raise ValueError(
                "This pose belongs to a different hand model. Use an official Inspire FTP pose; old R_/L_ poses cannot be reused directly."
            )
        if pose.get("quaternion_order") != "wxyz" or pose.get("units") != "m,rad":
            raise ValueError("Expected meters, radians, and wxyz quaternions")
        size = np.asarray(pose.get("block_size_m", []), dtype=float)
        if size.shape != (3,) or not np.isfinite(size).all() or np.any(size <= 0):
            raise ValueError("Pose must contain three finite positive object dimensions")
        migrated = not np.allclose(size, self.block_size, atol=1e-8, rtol=0)
        expected_names = self.joint_names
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

        block_pos, block_quat = transform("block_world")
        if migrated:
            # Preserve the old box's clearance above the horizontal support plane.
            vertical_axis = np.abs(quat_matrix(block_quat)[2])
            block_pos[2] += float(vertical_axis @ (self.block_size - size) / 2)
        relative_pos, relative_quat = transform("hand_in_block")
        hand_pos = block_pos + quat_matrix(block_quat) @ relative_pos
        hand_quat = quaternion_multiply(block_quat, relative_quat)
        fingers = pose.get("finger_targets")
        opened = pose["joints"] if fingers is None else fingers["open"]
        joints = np.array([opened[name] for name in self.joint_names], dtype=float)
        closing_delta = None
        if fingers is not None:
            closed = np.array([fingers["closed"][name] for name in self.joint_names], dtype=float)
            if (not np.isfinite(closed).all() or np.any(closed < self.limits[:, 0])
                    or np.any(closed > self.limits[:, 1])):
                raise ValueError("Saved closing targets must be finite and within joint limits")
            closing_delta = closed - joints
        if not np.all(np.isfinite(joints)):
            raise ValueError("Joint angles must be finite")
        self.reset()
        self._saved_closing_delta = closing_delta
        self.position[:] = hand_pos
        self.quaternion[:] = hand_quat
        self.data.qpos[self.block_adr : self.block_adr + 7] = np.r_[block_pos, block_quat]
        self.targets[:] = np.clip(joints, self.limits[:, 0], self.limits[:, 1])
        self.refresh()
        self.prepared_pose = self.pose()
        return migrated

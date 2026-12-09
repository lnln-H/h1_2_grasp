"""PD close/lift/hold sequence and physical grasp evaluation."""

import mujoco
import numpy as np

from h1_2_wbc.poses import interpolate_finger_targets


class HandGraspTask:
    def __init__(self, environment):
        """Close from measured angles with torque PD, then lift and hold."""
        self.env = environment
        self.cfg = environment.settings.task
        if self.env.simulating:
            raise ValueError("Pause physics before starting another grasp test")
        self.env.set_simulating(True)
        self._grasp_start_time = float(self.env.data.time)
        self._grasp_start_pos = self.env.position.copy()
        self._grasp_start_quat = self.env.quaternion.copy()
        self._block_start_z = float(self.env.data.xpos[self.env.block_id, 2])
        self._lift_block_offset = None
        self._stable_hold = 0.0
        fingers = self.env.prepared_pose["finger_targets"]
        self._opened = dict(fingers["open"])
        self._closed = dict(fingers["closed"])
        self._grasp_start = np.array([self._opened[n] for n in self.env.joint_names])
        self._grasp_target = np.array([self._closed[n] for n in self.env.joint_names])
        self.env.targets[:] = self._grasp_start
        self.env.grasp_phase = "closing"
        self.env.grasp_result = None

    def drive(self):
        elapsed = float(self.env.data.time) - self._grasp_start_time
        close_fraction = np.clip(elapsed / self.cfg.close_seconds, 0.0, 1.0)
        targets = interpolate_finger_targets(self._opened, self._closed, close_fraction)
        self.env.targets[:] = [targets[name] for name in self.env.joint_names]
        self.env.quaternion[:] = self._grasp_start_quat
        self.env.position[:] = self._grasp_start_pos
        if elapsed < self.cfg.close_seconds:
            self.env.grasp_phase = "closing"
            return
        if self._lift_block_offset is None:
            self._lift_block_offset = self.env.data.xpos[self.env.block_id] - self.env.data.xpos[self.env.hand_id]
        fraction = np.clip((elapsed - self.cfg.close_seconds) / self.cfg.lift_seconds, 0, 1)
        self.env.position[2] += self.cfg.lift_height * fraction * fraction * (3 - 2 * fraction)
        self.env.grasp_phase = "lifting" if elapsed < self.cfg.close_seconds + self.cfg.lift_seconds else "holding"

    def grasp_measurements(self):
        """Check actual lift and load-bearing contacts, excluding floor support."""
        force = np.zeros(6)
        hand_force = 0.0
        floor_support = False
        for i, contact, other in self.env._block_contacts():
            mujoco.mj_contactForce(self.env.model, self.env.data, i, force)
            normal_force = max(0.0, float(force[0]))
            if other == 0 and normal_force > self.cfg.min_normal_force:
                floor_support = True
            elif other == self.env.hand_id or self.env.finger_chain(other):
                hand_force += normal_force
        offset = self.env.data.xpos[self.env.block_id] - self.env.data.xpos[self.env.hand_id]
        return {
            "block_lift_m": float(self.env.data.xpos[self.env.block_id, 2]) - self._block_start_z,
            "hand_lift_m": float(self.env.data.xpos[self.env.hand_id, 2] - self._grasp_start_pos[2]),
            "follow_error_m": float(np.linalg.norm(offset - self._lift_block_offset))
            if self._lift_block_offset is not None
            else 0.0,
            "hand_normal_force_n": hand_force,
            "floor_support": floor_support,
        }

    def check(self):
        if self.env.grasp_phase != "holding":
            return
        metrics = self.grasp_measurements()
        supported = (
            metrics["block_lift_m"] >= self.cfg.min_lift
            and metrics["follow_error_m"] <= self.cfg.max_follow_error
            and metrics["hand_normal_force_n"] > self.cfg.min_normal_force
            and not metrics["floor_support"]
        )
        self._stable_hold = self._stable_hold + self.env.model.opt.timestep if supported else 0.0
        elapsed = float(self.env.data.time) - self._grasp_start_time
        if elapsed + 1e-9 < self.cfg.close_seconds + self.cfg.lift_seconds + self.cfg.hold_seconds:
            return
        self.env.grasp_result = {
            "success": self._stable_hold + 1e-9 >= self.cfg.required_hold,
            "stable_hold_s": self._stable_hold,
            "elapsed_s": elapsed,
            "close_delta_rad": self.cfg.close_delta,
            "joint_targets": dict(zip(self.env.joint_names, self._grasp_target.tolist())),
            **metrics,
        }
        self.env.grasp_phase = "done"

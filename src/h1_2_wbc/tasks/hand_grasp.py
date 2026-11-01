"""PD close/lift/hold sequence and physical grasp evaluation."""

import mujoco
import numpy as np


class HandGraspTask:
    CLOSE_DELTA = 0.1  # radians, positive flexion for both mirrored hands
    CLOSE_TIME = 1.5
    LIFT_TIME = 2.0
    HOLD_TIME = 1.0
    LIFT_HEIGHT = 0.10
    MIN_BLOCK_LIFT = 0.05
    MAX_FOLLOW_ERROR = 0.03
    REQUIRED_HOLD = 0.5

    def __init__(self, environment):
        """Close from measured angles with XML PD servos, then lift and hold."""
        self.env = environment
        if self.env.simulating:
            raise ValueError("Pause physics before starting another grasp test")
        self.env.set_simulating(True)
        self._grasp_start_time = float(self.env.data.time)
        self._grasp_start_pos = self.env.position.copy()
        self._grasp_start_quat = self.env.quaternion.copy()
        self._block_start_z = float(self.env.data.xpos[self.env.block_id, 2])
        self._lift_block_offset = None
        self._stable_hold = 0.0
        current = self.env.data.qpos[self.env.qadr].copy()
        self._grasp_target = np.clip(current + self.CLOSE_DELTA, self.env.limits[:, 0], self.env.limits[:, 1])
        self._grasp_target[self.env.thumb_yaw] = current[self.env.thumb_yaw]
        self.env.data.ctrl[:] = self._grasp_target
        self.env.grasp_phase = "closing"
        self.env.grasp_result = None

    def drive(self):
        elapsed = float(self.env.data.time) - self._grasp_start_time
        self.env.data.ctrl[:] = self._grasp_target
        self.env.quaternion[:] = self._grasp_start_quat
        self.env.position[:] = self._grasp_start_pos
        if elapsed < self.CLOSE_TIME:
            self.env.grasp_phase = "closing"
            return
        if self._lift_block_offset is None:
            self._lift_block_offset = self.env.data.xpos[self.env.block_id] - self.env.data.xpos[self.env.hand_id]
        fraction = np.clip((elapsed - self.CLOSE_TIME) / self.LIFT_TIME, 0, 1)
        self.env.position[2] += self.LIFT_HEIGHT * fraction * fraction * (3 - 2 * fraction)
        self.env.grasp_phase = "lifting" if elapsed < self.CLOSE_TIME + self.LIFT_TIME else "holding"

    def grasp_measurements(self):
        """Check actual lift and load-bearing contacts, excluding floor support."""
        force = np.zeros(6)
        hand_force = 0.0
        floor_support = False
        for i, contact, other in self.env._block_contacts():
            mujoco.mj_contactForce(self.env.model, self.env.data, i, force)
            normal_force = max(0.0, float(force[0]))
            if other == 0 and normal_force > 0.05:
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
            metrics["block_lift_m"] >= self.MIN_BLOCK_LIFT
            and metrics["follow_error_m"] <= self.MAX_FOLLOW_ERROR
            and metrics["hand_normal_force_n"] > 0.05
            and not metrics["floor_support"]
        )
        self._stable_hold = self._stable_hold + self.env.model.opt.timestep if supported else 0.0
        elapsed = float(self.env.data.time) - self._grasp_start_time
        if elapsed + 1e-9 < self.CLOSE_TIME + self.LIFT_TIME + self.HOLD_TIME:
            return
        self.env.grasp_result = {
            "success": self._stable_hold + 1e-9 >= self.REQUIRED_HOLD,
            "stable_hold_s": self._stable_hold,
            "elapsed_s": elapsed,
            "close_delta_rad": self.CLOSE_DELTA,
            "joint_targets": dict(zip(self.env.joint_names, self._grasp_target.tolist())),
            **metrics,
        }
        self.env.grasp_phase = "done"

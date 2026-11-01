"""Coupled finger point IK for paused pose editing."""

import mujoco
import numpy as np


class FingerIK:
    def __init__(self, environment):
        self.env = environment

    def solve(self, body_id, local_point, target):
        """Damped least-squares point IK, restricted to the selected finger chain.

        Editing only: simulating contacts should not be bypassed by kinematic IK.
        """
        if self.env.simulating:
            return
        chain = self.env.finger_chain(body_id)
        if not chain:
            return
        jac = np.zeros((3, self.env.model.nv))
        for _ in range(12):
            point = self.env.data.xpos[body_id] + self.env.data.xmat[body_id].reshape(3, 3) @ local_point
            error = np.asarray(target) - point
            if np.linalg.norm(error) < 0.0002:
                break
            mujoco.mj_jac(self.env.model, self.env.data, jac, None, point, body_id)
            j = jac @ self.env.coupling[:, chain]
            delta = j.T @ np.linalg.solve(j @ j.T + 0.00003 * np.eye(3), error)
            self.env.data.ctrl[chain] = np.clip(
                self.env.data.ctrl[chain] + np.clip(delta, -0.12, 0.12),
                self.env.limits[chain, 0],
                self.env.limits[chain, 1],
            )
            self.env.refresh()

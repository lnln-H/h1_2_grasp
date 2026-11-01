"""Joint-space hand PD, bounded by the official motor effort limits."""

import numpy as np


class HandPD:
    def __init__(self, model, kp=10.0, kd=0.05):
        self.model = model
        self.kp, self.kd = kp, kd
        joints = model.actuator_trnid[:, 0]
        self.qadr = model.jnt_qposadr[joints]
        self.vadr = model.jnt_dofadr[joints]
        self.lower = model.actuator_ctrlrange[:, 0]
        self.upper = model.actuator_ctrlrange[:, 1]

    def compute(self, data, targets):
        torque = self.kp * (targets - data.qpos[self.qadr]) - self.kd * data.qvel[self.vadr]
        return np.clip(torque, self.lower, self.upper)

"""Joint-space hand PD, bounded by the official motor effort limits."""

from h1_2_wbc.control.pd import pd_torque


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
        return pd_torque(
            targets, data.qpos[self.qadr], data.qvel[self.vadr], self.kp, self.kd,
            lower=self.lower, upper=self.upper,
        )

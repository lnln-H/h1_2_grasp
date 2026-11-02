"""Position tracking controller used by the simulation environment."""

import numpy as np


class JointPDTracker:
    """Rate-limit position targets and compute actuator-limited PD torques."""

    def __init__(self, kp, kd, speed, limits, control_dt):
        self.kp = np.asarray(kp, dtype=float).copy()
        self.kd = np.asarray(kd, dtype=float).copy()
        self.speed = np.asarray(speed, dtype=float).copy()
        self.limits = np.asarray(limits, dtype=float).copy()
        self.control_dt = control_dt
        if any(not np.isfinite(g).all() or np.any(g < 0) for g in (self.kp, self.kd)):
            raise ValueError("Configured PD gains must be finite and non-negative")
        if not np.isfinite(self.speed).all() or np.any(self.speed <= 0):
            raise ValueError("Configured joint speeds must be finite and positive")
        self.command = np.zeros_like(self.kp)

    def reset(self, position):
        self.command = np.asarray(position, dtype=float).copy()

    def set_target(self, target):
        delta = np.clip(target - self.command, -self.speed * self.control_dt, self.speed * self.control_dt)
        self.command += delta

    def torque(self, position, velocity, feedforward):
        result = self.kp * (self.command - position) - self.kd * velocity + feedforward
        if not np.isfinite(result).all():
            raise ValueError("Controller generated non-finite actuator torque")
        return np.clip(result, self.limits[:, 0], self.limits[:, 1])

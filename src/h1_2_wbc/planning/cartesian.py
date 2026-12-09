"""Cartesian line and shortest-arc orientation interpolation, without a platform."""
import numpy as np
from scipy.spatial.transform import Rotation


class CartesianSegment:
    def __init__(self, start_position, start_rotation, end_position, end_rotation):
        self.start = np.asarray(start_position, dtype=float).copy()
        self.delta = np.asarray(end_position, dtype=float) - self.start
        self.rotation = Rotation.from_matrix(start_rotation)
        self.rotvec = (self.rotation.inv() * Rotation.from_matrix(end_rotation)).as_rotvec()
        self.distance = float(np.linalg.norm(self.delta))
        self.angle = float(np.linalg.norm(self.rotvec))

    def pose(self, phase):
        phase = float(np.clip(phase, 0., 1.))
        return (self.start + phase * self.delta,
                (self.rotation * Rotation.from_rotvec(phase * self.rotvec)).as_matrix())

    def phase_step(self, translation_step, rotation_step):
        return min(1., translation_step / max(self.distance, 1e-12),
                   rotation_step / max(self.angle, 1e-12))

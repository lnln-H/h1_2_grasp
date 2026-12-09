"""Kinematic grasp candidates without a simulation lifecycle or physics loop."""

import numpy as np
from scipy.spatial.transform import Rotation

from h1_2_wbc.planning.motion import TaskMotion
from .templates import GraspTemplateMixin
from .selection import GraspSelectionMixin


class GraspCandidateContext(GraspTemplateMixin, GraspSelectionMixin):
    """Combine shared template geometry and ranking for an external IK validator.

    The caller supplies ``_candidate_ik_reachable`` before selecting a pose.
    No simulation task, renderer, sensor, or actuator command is created.
    """

    def __init__(self, model, metadata, config):
        self.motion = TaskMotion(model, metadata, config)
        self.config, self.cfg = config, config.task
        self.failed_grasp_rotation = None
        self.outward_hand_yaw_deg = float(self.cfg.get("outward_hand_yaw_deg", 0.0))
        if not 0.0 <= self.outward_hand_yaw_deg <= 90.0:
            raise ValueError("task.outward_hand_yaw_deg must be between 0 and 90")
        self.outward_hand_yaw_rotations = (
            Rotation.from_euler(
                "z", [[-self.outward_hand_yaw_deg], [self.outward_hand_yaw_deg]], degrees=True,
            ).as_matrix() if self.outward_hand_yaw_deg else None
        )
        self.thumb_vectors = {}
        self.curobo_ik = None

    def close(self):
        close_solver = getattr(self.curobo_ik, "close", None)
        if close_solver is not None:
            close_solver()

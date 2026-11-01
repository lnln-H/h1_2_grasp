"""Coordinate hand editing, finger IK, and a grasp task."""

from h1_2_scene.controllers.finger_ik import FingerIK
from h1_2_scene.envs.hand import HandEnvironment
from h1_2_scene.tasks.hand_grasp import HandGraspTask


class GraspEditor(HandEnvironment):
    def __init__(self, side="right"):
        super().__init__(side)
        self.finger_ik = FingerIK(self)

    def reset(self):
        self.task = None
        super().reset()

    def start_grasp_test(self):
        self.task = HandGraspTask(self)

    def grasp_measurements(self):
        if self.task is None:
            raise ValueError("Start a grasp task before measuring lift")
        return self.task.grasp_measurements()

    def drag_finger(self, body_id, local_point, target):
        self.finger_ik.solve(body_id, local_point, target)

    def tick(self, seconds):
        if self.simulating:
            self._step_remainder += seconds
            steps = int((self._step_remainder + 1e-12) / self.model.opt.timestep)
            self._step_remainder -= steps * self.model.opt.timestep
            for _ in range(steps):
                testing = self.grasp_phase in ("closing", "lifting", "holding")
                if testing:
                    self.task.drive()
                self.step_physics()
                if testing:
                    self.refresh()
                    self.task.check()
            self.refresh()
        else:
            self.refresh()

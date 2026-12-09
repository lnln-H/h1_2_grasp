"""Coordinate hand editing, finger IK, and a grasp task."""

import mujoco
import numpy as np

from h1_2_wbc.configuration import asset_path, load_config, timing
from h1_2_wbc.simulation.controllers.finger_ik import FingerIK
from h1_2_wbc.simulation.controllers.hand_pd import HandPD
from h1_2_wbc.simulation.envs.hand import HandEnvironment
from h1_2_wbc.simulation.tasks.hand_grasp import HandGraspTask


class GraspEditor(HandEnvironment):
    def __init__(self, side="right", config=None, *, object_asset=None, block_size_m=None):
        self.settings = config if config is not None else load_config(config_name="editor")
        _, self.control_dt, _ = timing(self.settings)
        super().__init__(side, object_asset=object_asset or self.settings.object_asset, block_size_m=block_size_m)
        simulation = self.settings.simulation
        self.model.opt.gravity[:] = simulation.gravity
        self.model.body_gravcomp[:] = 0
        self.model.opt.timestep = 1 / simulation.physics_hz
        self.model.opt.impratio = simulation.impratio
        self.model.opt.iterations = simulation.iterations
        self.model.opt.ls_iterations = simulation.ls_iterations
        self.model.opt.integrator = getattr(mujoco.mjtIntegrator, "mjINT_" + simulation.integrator.upper())
        self.model.opt.cone = getattr(mujoco.mjtCone, "mjCONE_" + simulation.cone.upper())
        colliders = np.flatnonzero((self.model.geom_contype | self.model.geom_conaffinity) != 0)
        for key, value in simulation.contact.items():
            getattr(self.model, "geom_" + key)[colliders] = value
        self.model.geom("block_collision").friction[:] = self.object_spec.friction
        self.finger_ik = FingerIK(self)
        self.pd = HandPD(self.model, self.settings.controller.hand.kp, self.settings.controller.hand.kd)

    def reset(self):
        self.task = None
        self._next_control_time = 0.0
        super().reset()

    def set_simulating(self, enabled):
        super().set_simulating(enabled)
        self._next_control_time = self.data.time

    def start_grasp_test(self):
        self.task = HandGraspTask(self)
        self._next_control_time = self.data.time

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
                if testing and self.data.time + 1e-12 >= self._next_control_time:
                    self.task.drive()
                    self._next_control_time = self.data.time + self.control_dt
                # Track the 50 Hz target using fresh state at every physics step.
                torque = self.pd.compute(self.data, self.targets)
                self.step_physics(torque)
                if testing:
                    self.refresh()
                    self.task.check()
            self.refresh()
        else:
            self.refresh()

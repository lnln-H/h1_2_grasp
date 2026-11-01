"""Compose physics, robot control and wrist vision for task execution."""

from h1_2_wbc.controllers.workbench import WorkbenchController
from h1_2_wbc.envs.workbench import WorkbenchEnvironment
from h1_2_wbc.perception.wrist import WristVision


class Workbench:
    def __init__(self, environment=None, config=None):
        self.env = environment if environment is not None else WorkbenchEnvironment(config)
        self.controller = WorkbenchController(self.env)
        self.vision = WristVision(self.env)
        self.model, self.data, self.config = self.env.model, self.env.data, self.env.config
        self.object_body, self.switch_q = self.env.object_body, self.env.switch_q
        self.observation = None
        self.switch_observation = None

    @property
    def switch_state(self):
        return self.env.switch_state

    @switch_state.setter
    def switch_state(self, value):
        self.env.switch_state = value

    @property
    def last_rgb(self):
        return self.env.last_rgb

    def reset(self):
        self.controller.reset()
        self.observation = self.switch_observation = None

    def move(self, position, **kwargs):
        self.controller.move(position, **kwargs)

    def set_hand(self, closure, pointing=False):
        self.controller.set_hand(closure, pointing)

    def set_grasp_hand(self, closure):
        self.controller.set_grasp_hand(closure)

    def step(self):
        self.env.step_physics(self.controller.compute_torques())

    def render_camera(self, force=False):
        if not force and self.data.time - self.env.last_camera < 1 / self.env.settings.simulation.camera_hz:
            return self.last_rgb
        rgb, depth = self.env.capture_camera()
        if self.env.settings.task.name == "grasp":
            self.observation = self.vision.estimate_object(rgb, depth)
        else:
            self.switch_observation = self.vision.estimate_switch(rgb, depth)
        return rgb

    def hand_contacts(self):
        return self.env.hand_contacts()

    def opposing_contacts(self):
        return self.env.opposing_contacts()

    def close(self):
        self.env.close()

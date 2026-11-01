"""Newton viewer binding kept outside physics environments and task policies."""

import warp as wp


class NewtonSceneView:
    def __init__(self, environment, viewer, *, position=(3.0, -4.0, 2.2), pitch=-12.0):
        self.env, self.viewer = environment, viewer
        viewer.set_model(environment.model)
        viewer.set_camera(pos=wp.vec3(*position), pitch=pitch, yaw=140.0)
        if hasattr(viewer, "camera"):
            viewer.camera.fov = 55.0
        environment.apply_external_forces = viewer.apply_forces

    def begin(self):
        self.viewer.begin_frame(self.env.sim_time)
        self.viewer.log_state(self.env.state_0)
        if self.env.contacts is not None:
            self.viewer.log_contacts(self.env.contacts, self.env.state_0)

    def end(self):
        self.viewer.end_frame()

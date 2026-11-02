"""Newton ViewerGL window, input handling and rendering for workbench runs."""

import time
from collections import deque

from .workbench_recorder import reset_viewer_exit_state, resolve_camera


def create_workbench_viewer(config, environment, get_task, on_reset, on_hand):
    """Construct a viewer with the same interface for windowed and headless runs."""
    if config.run.headless or not config.viewer.enabled:
        return HeadlessWorkbenchViewer()
    return WorkbenchViewer(config, environment, get_task, on_reset, on_hand)


class HeadlessWorkbenchViewer:
    """No-window viewer; lets the simulation call render every iteration."""

    interactive = False

    def process_actions(self):
        pass

    def is_running(self):
        return True

    def should_step(self):
        return True

    def next_frame(self):
        pass

    def is_paused(self):
        return False

    def render(self):
        pass

    def close(self):
        pass


class WorkbenchViewer:
    interactive = True

    def __init__(self, config, environment, get_task, on_reset, on_hand):
        import newton.viewer
        import pyglet
        import warp as wp

        from .contact_visualization import solver_contact_display

        self.environment = environment
        self.config = config.viewer
        self.episode_count = int(config.run.episodes)
        self.task_name = config.task.name
        self.get_task, self.on_reset, self.on_hand = get_task, on_reset, on_hand
        if self.config.render_hz <= 0 or self.config.width <= 0 or self.config.height <= 0:
            raise ValueError("Viewer dimensions and render_hz must be positive")
        self._actions = deque()
        self._last_frame = -1.0
        self._step_cached = None
        self._keys = {}
        for action, name in self.config["keys"].items():
            symbol = getattr(pyglet.window.key, str(name).upper(), None)
            if not isinstance(symbol, int) or symbol in (pyglet.window.key.SPACE, pyglet.window.key.ESCAPE):
                raise ValueError(f"Invalid or reserved viewer key for {action}: {name}")
            if symbol in self._keys:
                raise ValueError(f"Duplicate viewer key: {name}")
            self._keys[symbol] = action
        reset_viewer_exit_state()
        self.viewer = newton.viewer.ViewerGL(width=self.config.width, height=self.config.height)
        camera_position, camera_lookat = resolve_camera(config)
        try:
            viewer = self.viewer
            viewer.renderer.set_title(self.config.title)
            viewer.set_model(environment.newton_model)
            viewer.show_contacts = self.config.show_contacts
            self.contact_display = solver_contact_display(
                viewer, environment.solver, config.simulation.contact_visualization
            )
            viewer.set_camera(wp.vec3(*camera_position))
            viewer.camera.look_at(tuple(camera_lookat))
            environment.apply_external_forces = viewer.apply_forces
            viewer.renderer.register_key_press(self._on_key)
            viewer.set_reset_callback(lambda: self._actions.append("reset"))
            viewer.register_ui_callback(self._draw_controls)
        except Exception:
            self.close()
            raise
        print(
            f"SPACE: pause | {self.config['keys'].reset}: reset scene/task | "
            f"{self.config['keys'].open_hand}/{self.config['keys'].close_hand}: open/close | ESC: close viewer",
            flush=True,
        )

    def _on_key(self, symbol, modifiers):
        if self.viewer.gui and self.viewer.gui.is_keyboard_capturing():
            return
        action = self._keys.get(symbol)
        if action is not None:
            self._actions.append(action)

    def _draw_controls(self, imgui):
        task, episode = self.get_task()
        imgui.separator()
        imgui.text(f"Task: {self.task_name} / {task.stage}")
        imgui.text(f"Trial: {episode} / {self.episode_count}")
        imgui.text(f"Time: {self.environment.data.time:.2f} s")
        if imgui.button(f"Reset [{self.config['keys'].reset}]"):
            self._actions.append("reset")
        if imgui.button(f"Open hand [{self.config['keys'].open_hand}]"):
            self._actions.append("open_hand")
        imgui.same_line()
        if imgui.button(f"Close hand [{self.config['keys'].close_hand}]"):
            self._actions.append("close_hand")
        if task.finished:
            imgui.text_wrapped(task.reason or ("Task succeeded" if task.success else "Task failed"))

    def process_actions(self):
        while self._actions:
            action = self._actions.popleft()
            if action == "reset":
                self.on_reset()
                self.viewer._paused = False
            elif action == "open_hand":
                self.on_hand(0)
            elif action == "close_hand":
                self.on_hand(1)

    def is_running(self):
        return self.viewer.is_running()

    def should_step(self):
        # ViewerGL consumes a pending single-step request here, so the answer
        # is cached for the frame instead of being asked twice.
        if self._step_cached is None:
            self._step_cached = self.viewer.should_step()
        return self._step_cached

    def next_frame(self):
        self._step_cached = None

    def is_paused(self):
        return self.viewer.is_paused()

    def render(self):
        """Render at the configured frequency; restore GL after RGB-D capture."""
        import cv2

        from .display import camera_overlay

        now = time.monotonic()
        if now - self._last_frame < 1 / self.config.render_hz:
            return
        self._last_frame = now
        env, viewer = self.environment, self.viewer
        if self.config.camera_window:
            env.render_camera()
        viewer.renderer.window.switch_to()
        if self.config.camera_window and env.last_rgb is not None:
            image = camera_overlay(env, self.get_task().stage, viewer.is_paused())
            viewer.log_image("Wrist RGB-D", cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
        viewer.begin_frame(float(env.data.time))
        viewer.log_state(env.state_0)
        self.contact_display.draw(env.state_0)
        viewer.end_frame()

    def close(self):
        self.environment.apply_external_forces = None
        if not self.viewer.renderer.has_exit():
            self.viewer.renderer.window.switch_to()
        self.viewer.close()

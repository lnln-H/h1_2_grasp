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
    frustum_display = None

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

        from .camera_frustum import CameraFrustumDisplay
        from .contact_visualization import solver_contact_display

        self.environment = environment
        self.config = config.viewer
        self.episode_count = int(config.run.episodes)
        self.task_name = config.task.name
        self.get_task, self.on_reset, self.on_hand = get_task, on_reset, on_hand
        if (
            self.config.render_hz <= 0
            or self.config.width <= 0
            or self.config.height <= 0
            or self.config.get("camera_overlay_width", 360) <= 0
            or self.config.get("camera_overlay_margin", 16) < 0
        ):
            raise ValueError("Viewer dimensions, render_hz, and camera overlay settings are invalid")
        self._camera_image_name = "Wrist camera"
        self._preview_angle = 0.0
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
            from .viewer_chinese import install_chinese
            install_chinese(viewer)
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
            viewer.register_ui_callback(self._draw_camera_overlay, position="free")
            self.frustum_display = None
            if config.viewer.get("show_camera_frustums", True):
                # Colour follows the camera name (see CameraFrustumDisplay.COLORS),
                # so the green frustum always matches the previewed wrist_camera.
                names = tuple(c for c in ("wrist_camera", "left_wrist_camera") if c in environment.camera_names)
                if names:
                    self.frustum_display = CameraFrustumDisplay(
                        config, environment.model, environment.data, names
                    )
                    self.frustum_display.attach(viewer)
        except Exception:
            self.close()
            raise
        print(
            f"SPACE: pause | {self.config['keys'].reset}: reset scene/task | "
            f"{self.config['keys'].open_hand}/{self.config['keys'].close_hand}: open/close | "
            "B: 开灯 | N: 关灯（识别后）| ESC: close viewer",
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
        from .viewer_chinese import STAGES
        task_label = {"switch": "墙面开关", "grasp": "物块抓取"}.get(self.task_name, self.task_name)
        stage_label = STAGES.get(task.stage, task.stage)
        if self.task_name == "switch" and getattr(task, "source", "vision") == "sim":
            stage_label = {"OBSERVE_SWITCH": "获取开关真实位姿", "VERIFY_SWITCH": "确认开关实际挡位"}.get(task.stage, stage_label)
        imgui.text(f"任务：{task_label} / {stage_label}")
        imgui.text(f"回合：{episode} / {self.episode_count}")
        imgui.text(f"仿真时间：{self.environment.data.time:.2f} 秒")
        if imgui.button(f"Reset [{self.config['keys'].reset}]"):
            self._actions.append("reset")
        if imgui.button(f"Open hand [{self.config['keys'].open_hand}]"):
            self._actions.append("open_hand")
        imgui.same_line()
        if imgui.button(f"Close hand [{self.config['keys'].close_hand}]"):
            self._actions.append("close_hand")
        if self.task_name == "switch":
            source_label = "仿真真实位姿" if task.source == "sim" else "腕部 RGB-D 视觉"
            imgui.text(f"定位来源：{source_label}")
            ready = task.stage in ("WAIT_COMMAND", "DONE")
            if ready:
                imgui.text("已就绪，可选择下一次开关操作")
                if task.detected_center is not None:
                    x, y, z = task.detected_center
                    imgui.text(f"目标位置：{x:.3f}, {y:.3f}, {z:.3f} 米")
            imgui.begin_disabled(not ready)
            if imgui.button("开灯 [B]"):
                self._actions.append("switch_on")
            imgui.same_line()
            if imgui.button("关灯 [N]"):
                self._actions.append("switch_off")
            imgui.end_disabled()
            if task.finished:
                imgui.text("动作已结束，保持当前灯状态")
                imgui.text("仅按 R 才重置场景")
        if task.finished:
            imgui.text_wrapped(task.reason or ("Task succeeded" if task.success else "Task failed"))

    def _draw_camera_overlay(self, imgui):
        """Pin the wrist-camera texture to the lower-right of the main viewport."""
        if not self.config.camera_window or self.environment.last_rgb is None:
            return
        logger = getattr(self.viewer, "_image_logger", None)
        texture = None
        if logger is not None:
            try:
                texture = logger.get_texture(self.viewer._qualify(self._camera_image_name))
            except (AttributeError, KeyError):
                texture = None
        if texture is None:
            return
        texture_id, texture_width, texture_height = texture
        scale = self.viewer.gui.ui.dpi_scale
        width = float(self.config.get("camera_overlay_width", 360)) * scale
        height = width * texture_height / texture_width
        margin = float(self.config.get("camera_overlay_margin", 16)) * scale
        padding = 5.0 * scale
        viewport = imgui.get_main_viewport()
        pos = imgui.ImVec2(
            viewport.work_pos.x + viewport.work_size.x - margin,
            viewport.work_pos.y + viewport.work_size.y - margin,
        )
        imgui.set_next_window_pos(pos, pivot=imgui.ImVec2(1.0, 1.0))
        imgui.set_next_window_size(imgui.ImVec2(width + 2 * padding, height + 2 * padding))
        imgui.set_next_window_bg_alpha(0.82)
        flags = (
            imgui.WindowFlags_.no_decoration.value
            | imgui.WindowFlags_.no_resize.value
            | imgui.WindowFlags_.no_saved_settings.value
            | imgui.WindowFlags_.no_focus_on_appearing.value
            | imgui.WindowFlags_.no_nav.value
            | imgui.WindowFlags_.no_move.value
        )
        imgui.push_style_var(imgui.StyleVar_.window_padding, imgui.ImVec2(padding, padding))
        try:
            if imgui.begin("##wrist_camera_overlay", flags=flags):
                imgui.image(
                    imgui.ImTextureRef(texture_id),
                    imgui.ImVec2(width, height),
                    uv0=imgui.ImVec2(0.0, 0.0),
                    uv1=imgui.ImVec2(1.0, 1.0),
                )
            imgui.end()
        finally:
            imgui.pop_style_var()

    def process_actions(self):
        while self._actions:
            action = self._actions.popleft()
            if action == "reset":
                self.on_reset()
                self.viewer._paused = False
            elif action in ("switch_on", "switch_off"):
                task, _ = self.get_task()
                if hasattr(task, "request_switch"):
                    task.request_switch(action == "switch_on")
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

        from .display import camera_overlay, matching_hand_angle

        now = time.monotonic()
        if now - self._last_frame < 1 / self.config.render_hz:
            return
        self._last_frame = now
        env, viewer = self.environment, self.viewer
        if self.config.camera_window:
            # Match the preview to the exact state displayed below, rather
            # than reusing a 20 Hz sensor frame in a 50 Hz viewer.
            env.render_camera(force=True)
        viewer.renderer.window.switch_to()
        if self.config.camera_window and env.last_rgb is not None:
            # get_task() returns (task, episode) in the runtime interface.
            task, _ = self.get_task()
            if self.config.get("camera_preview_align_hand", True):
                angle = matching_hand_angle(env.model, env.data, viewer.camera)
                if angle is not None:
                    self._preview_angle = angle
            else:
                self._preview_angle = 0.0
            image = camera_overlay(env, task.stage, viewer.is_paused(), self._preview_angle)
            viewer.log_image(self._camera_image_name, cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
            # This texture is rendered by our fixed lower-right overlay rather
            # than ImageLogger's separate movable image window.
            logger = getattr(viewer, "_image_logger", None)
            if logger is not None:
                logger._selected = None
        viewer.begin_frame(float(env.data.time))
        viewer.log_state(env.state_0)
        self.contact_display.draw(env.state_0)
        if self.frustum_display is not None:
            self.frustum_display.draw()
        viewer.end_frame()

    def close(self):
        self.environment.apply_external_forces = None
        if not self.viewer.renderer.has_exit():
            self.viewer.renderer.window.switch_to()
        self.viewer.close()

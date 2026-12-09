"""Optional offscreen video and still-frame capture for workbench runs."""

import re

import numpy as np


def reset_viewer_exit_state():
    """Clear pyglet's process-wide event-loop exit flag.

    Newton's ViewerGL is driven by the single ``pyglet.app.event_loop``, and
    closing any window (or discarding a headless viewer unrendered) leaves
    ``has_exit`` set for the whole process. Every viewer created afterwards
    then skips rendering and returns black frames from ``get_frame()``. All
    workbench viewers are created and driven in this one thread, so clearing
    the flag before creating a view is safe.
    """
    import pyglet.app

    pyglet.app.event_loop.has_exit = False


def resolve_camera(config):
    """Return the (position, look-at) overview camera of a scene, in metres.

    A scene may describe its camera as a rig - ``viewer_camera_focus``,
    ``viewer_camera_direction`` and ``viewer_camera_distance`` - instead of a
    fixed pose, so that moving the object region or switching the control mode
    keeps the robot, the hand and the manipulated object in frame. The rig lives
    in ``config/scene`` because where the camera must sit depends on the scene:
    a scene with a wall only offers views from one side.
    """
    viewer = config.viewer
    scene = config.get("scene", {})
    focus = scene.get("viewer_camera_focus") if hasattr(scene, "get") else None
    direction = scene.get("viewer_camera_direction") if hasattr(scene, "get") else None
    distance = scene.get("viewer_camera_distance") if hasattr(scene, "get") else None
    if focus is not None and direction is not None and distance is not None:
        direction = np.asarray([float(v) for v in direction], dtype=float)
        focus = np.asarray([float(v) for v in focus], dtype=float)
        if not np.isfinite(direction).all() or np.linalg.norm(direction) < 1e-9 or float(distance) <= 0.0:
            raise ValueError("scene viewer_camera_direction and viewer_camera_distance must define a camera rig")
        if not np.isfinite(focus).all() or not focus.any():
            raise ValueError("scene viewer_camera_focus must be a non-zero world point")
        position = focus + direction / np.linalg.norm(direction) * float(distance)
        return position, focus
    position = np.asarray([float(v) for v in viewer.camera_position], dtype=float)
    lookat = np.asarray([float(v) for v in viewer.camera_lookat], dtype=float)
    if (position.shape != (3,) or lookat.shape != (3,)
            or not np.isfinite(np.r_[position, lookat]).all()
            or np.linalg.norm(position - lookat) < 1e-6):
        raise ValueError("viewer camera_position and camera_lookat must define a valid camera")
    return position, lookat


class WorkbenchRecorder:
    """Render Newton simulation state only when a frame is requested."""

    def __init__(self, config, env, output):
        import cv2
        import newton.viewer
        import warp as wp

        self.cv2, self.newton_viewer, self.wp = cv2, newton.viewer, wp
        self.cfg, self.env, self.output = config.run.capture, env, output
        cfg = self.cfg
        if cfg.width <= 0 or cfg.height <= 0 or cfg.width % 2 or cfg.height % 2:
            raise ValueError("run.capture width and height must be positive even numbers")
        if cfg.fps <= 0 or cfg.fps > config.simulation.control_hz:
            raise ValueError("run.capture.fps must be positive and no greater than the control frequency")
        if cfg.camera != "overview":
            raise ValueError("run.capture.camera must be overview; use run.snapshot for the wrist sensor")
        self.renderer = self.writer = None
        self.frames = 0
        self.elapsed = 0.0
        self.last_stage = None
        self.frame_index = 0
        self.camera_position, self.camera_lookat = resolve_camera(config)
        self.episode = None
        self.media = output
        self.video_path, self.frames_dir, self.final_path = output / "video.mp4", output / "frames", output / "final.png"
        self.episodes_recorded = 0
        if cfg.stage_frames:
            (output / "frames").mkdir(parents=True, exist_ok=True)

    def start_episode(self, episode, stage):
        """Begin a trial; a single trial keeps the plain names in run.output_dir."""
        if self.episode is not None:
            raise RuntimeError("Call end_episode() before recording another trial")
        self.episode = int(episode)
        prefix = "" if self.episode == 1 else f"episode_{self.episode:03d}_"
        self.media.mkdir(parents=True, exist_ok=True)
        self.video_path = self.media / f"{prefix}video.mp4"
        self.final_path = self.media / f"{prefix}final.png"
        self.frames_dir = self.media / f"{prefix}frames"
        self.frames = self.frame_index = 0
        self.elapsed = 0.0
        self.last_stage = None
        self.capture(stage)

    def end_episode(self):
        """Flush this trial's video and forget its bookkeeping."""
        self._release()
        self.episode = None
        self.episodes_recorded += 1

    def _open(self):
        """Create the offscreen viewer; new headless viewers start with no frames."""
        try:
            reset_viewer_exit_state()
            self.renderer = self.newton_viewer.ViewerGL(
                width=int(self.cfg.width), height=int(self.cfg.height), headless=True
            )
            self.renderer.set_model(self.env.newton_model)
            self.renderer.set_camera(self.wp.vec3(*self.camera_position))
            self.renderer.camera.look_at(tuple(self.camera_lookat))
        except Exception as error:
            self.renderer = None
            raise RuntimeError("Could not initialize the headless Newton ViewerGL recorder; check graphics access") from error

    def _render(self):
        viewer = self.renderer
        viewer.renderer.window.switch_to()
        viewer.begin_frame(float(self.env.data.time))
        viewer.log_state(self.env.state_0)
        viewer.end_frame()
        return viewer.get_frame(render_ui=False).numpy()

    def _image(self):
        if self.renderer is None:
            self._open()
        rgb = self._render()
        if not rgb.any():
            # A black frame means rendering was skipped. Never write it as
            # evidence; retry once from a freshly reset viewer instead.
            self.renderer.is_running()
            rgb = self._render()
        if not rgb.any():
            raise RuntimeError("Headless Newton ViewerGL returned an empty frame; check graphics access")
        if rgb.shape[:2] != (int(self.cfg.height), int(self.cfg.width)):
            # Retina/high-DPI framebuffers can be larger than the requested window.
            rgb = self.cv2.resize(rgb, (int(self.cfg.width), int(self.cfg.height)), interpolation=self.cv2.INTER_AREA)
        return self.cv2.cvtColor(rgb, self.cv2.COLOR_RGB2BGR)

    def _save(self, file, image):
        if not self.cv2.imwrite(str(file), image):
            raise RuntimeError(f"Could not write capture frame: {file}")

    def capture(self, stage, *, advance_dt=0.0, final=False):
        self.elapsed += advance_dt
        stage_changed = self.cfg.stage_frames and stage != self.last_stage
        video_due = self.cfg.video and (
            self.elapsed * self.cfg.fps + 1e-8 >= self.frames + 1 or (final and self.frames == 0)
        )
        if not (stage_changed or video_due or (final and self.cfg.final_frame)):
            return
        image = self._image()
        if video_due:
            if self.writer is None:
                self.writer = self.cv2.VideoWriter(
                    str(self.video_path), self.cv2.VideoWriter_fourcc(*"mp4v"),
                    float(self.cfg.fps), (int(self.cfg.width), int(self.cfg.height)),
                )
                if not self.writer.isOpened():
                    raise RuntimeError("Could not open the MP4 video encoder")
            self.writer.write(image)
            self.frames += 1
        if stage_changed:
            label = re.sub(r"[^A-Za-z0-9_-]+", "_", str(stage)) or "stage"
            self.frames_dir.mkdir(parents=True, exist_ok=True)
            self._save(self.frames_dir / f"{self.frame_index:03d}_{label}.png", image)
            self.frame_index += 1
            self.last_stage = stage
        if final and self.cfg.final_frame:
            self._save(self.final_path, image)

    def _release(self):
        if self.writer is not None:
            self.writer.release()
            self.writer = None

    def close(self):
        self._release()
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

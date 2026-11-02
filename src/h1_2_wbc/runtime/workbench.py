"""Run a workbench task through the environment and configured viewer."""

import csv
import json
import os
import sys
import time

import numpy as np
from omegaconf import OmegaConf

from h1_2_wbc.configuration import timing
from h1_2_wbc.envs.interaction import WorkbenchState, hand_object_contacts
from h1_2_wbc.paths import PROJECT_DIR


class WorkbenchSimulation:
    """Own the environment, task lifecycle, viewer and experiment outputs."""

    def __init__(self, config, task_factory):
        timing(config)
        if config.run.seconds <= 0 or config.run.log_hz <= 0:
            raise ValueError("run.seconds and run.log_hz must be positive")
        if (config.run.headless or not config.viewer.enabled) and sys.platform.startswith("linux"):
            os.environ.setdefault("MUJOCO_GL", "egl")
        self.config, self.task_factory = config, task_factory
        self.output = PROJECT_DIR / config.run.output_dir
        self.output.mkdir(parents=True, exist_ok=True)
        OmegaConf.save(config, self.output / "config.yaml", resolve=True)
        self.env = self.viewer = None
        self.controller = self.task = self.state = None
        self.rows, self.last_log = [], -1.0
        self.start_wall = None
        self.rng = np.random.default_rng(config.run.seed)

    def __enter__(self):
        from h1_2_wbc.envs.workbench import WorkbenchEnvironment

        self.env = WorkbenchEnvironment(config=self.config)
        self.start_wall = time.monotonic()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        try:
            if self.viewer is not None:
                self.viewer.close()
        finally:
            if self.env is not None:
                self.env.close()

    def make_task(self):
        """Reset the physical state and recreate the task and its controller."""
        from h1_2_wbc.controllers.workbench import WorkbenchController

        reset_options = self._task_reset_options()
        _, info = self.env.reset(options=reset_options)
        self.controller = WorkbenchController(self.env.model, self.env.config, self.config)
        positions = self.controller.reset(WorkbenchState(**info["state"]))
        _, info = self.env.reset(options={"joint_position": positions, **reset_options})
        self.state = WorkbenchState(**info["state"])
        self.controller.update(self.state)
        self.task = self.task_factory(self.controller, self.config, self.state)
        self.last_log = -1.0

    def _task_reset_options(self):
        """Sample one task pose and reuse it across the two-stage robot reset."""
        task = self.config.task
        if not bool(task.get("randomize_object", False)):
            return {}
        if self.env.object_q is None:
            raise ValueError("Object randomization requires an object_free joint")
        default_position = self.env.model.qpos0[self.env.object_q : self.env.object_q + 3]
        position = default_position.copy()
        region = task.object_xy_region
        if region.shape != "ellipse":
            raise ValueError("task.object_xy_region.shape must be ellipse")
        center = np.asarray(region.center, dtype=float)
        radii = np.asarray(region.radii, dtype=float)
        if center.shape != (2,) or radii.shape != (2,) or not np.isfinite(np.r_[center, radii]).all():
            raise ValueError("task.object_xy_region center/radii must contain two finite values")
        if np.any(radii <= 0):
            raise ValueError("task.object_xy_region radii must be positive")
        # sqrt gives uniform area density instead of clustering at the center.
        radius = np.sqrt(self.rng.random())
        angle = self.rng.uniform(0.0, 2.0 * np.pi)
        position[:2] = center + radius * radii * np.array([np.cos(angle), np.sin(angle)])
        print(f"random object position: {np.array2string(position, precision=4)}", flush=True)
        return {"object_position": position}

    def _advance(self):
        if not self.task.finished:
            detect, force = self.task.camera_request(self.state)
            if detect is not None:
                self.state = self.env.observe(detect=detect, force_camera=force)
        # Keep calling the task after DONE/FAILED so long-running interactive
        # sessions can maintain grasps and update their controller state.
        action = self.task.act(self.state)
        _, _, _, _, info = self.env.step(action)
        self.state = WorkbenchState(**info["state"])
        if self.state.time - self.last_log >= 1 / self.config.run.log_hz - 1e-9:
            self.last_log = self.state.time
            position = self.state.object_position.tolist() if self.state.object_position is not None else [None] * 3
            self.rows.append(
                [
                    self.state.time,
                    self.task.stage,
                    *position,
                    self.state.switch_angle,
                    len(hand_object_contacts(self.state.contacts)),
                    float(np.max(np.abs(self.state.torque))),
                ]
            )

    def simulate(self):
        """Advance one control period per iteration and let the viewer schedule rendering."""
        from h1_2_wbc.apps.workbench_viewer import create_workbench_viewer

        if self.task is None:
            raise RuntimeError("Call make_task() before simulate()")
        self.viewer = create_workbench_viewer(
            self.config, self.env, lambda: self.task, self.make_task, lambda closure: self.controller.set_hand(closure)
        )
        run = self.config.run
        while self.viewer.is_running():
            within_time_limit = self.env.data.time + self.env.control_dt * 0.5 < run.seconds
            keep_window_open = self.viewer.interactive and run.keep_window_open
            if not within_time_limit and not keep_window_open:
                break
            tick_wall = time.monotonic()
            self.viewer.process_actions()
            if self.viewer.should_step():
                self._advance()
            self.viewer.render()
            if self.task.finished and run.stop_on_completion and not keep_window_open:
                break
            if self.viewer.interactive and run.realtime:
                delay = self.env.control_dt - (time.monotonic() - tick_wall)
                if delay > 0:
                    time.sleep(delay)
        if run.snapshot:
            self._save_snapshot()
        result = self._result()
        self._save_results(result)
        print(json.dumps(result, indent=2))
        if run.require_success and not (self.task.finished and self.task.success):
            raise RuntimeError(f"{self.config.task.name} did not succeed: {self.task.stage}: {self.task.reason}")
        return result

    def _save_snapshot(self):
        import cv2

        from h1_2_wbc.apps.display import camera_overlay

        self.env.render_camera(True)
        cv2.imwrite(str(self.output / "wrist.png"), camera_overlay(self.env, self.task.stage, self.viewer.is_paused()))

    def _result(self):
        env, task, cfg = self.env, self.task, self.config
        result = dict(
            task=cfg.task.name,
            backend="newton.solvers.SolverMuJoCo",
            use_mujoco_cpu=True,
            simulated_seconds=float(env.data.time),
            physics_hz=cfg.simulation.physics_hz,
            control_hz=cfg.simulation.control_hz,
            physics_steps=env.physics_steps,
            control_steps=env.control_steps,
            wall_seconds=time.monotonic() - self.start_wall,
            base_fixed=not cfg.simulation.robot.floating_base,
            gravity=list(cfg.simulation.gravity),
            stage=task.stage,
            finished=task.finished,
            success=task.success,
            reason=task.reason,
            events=task.events,
        )
        result.update(task.result_details(self.state))
        return result

    def _save_results(self, result):
        (self.output / "last_run.json").write_text(json.dumps(result, indent=2))
        with (self.output / "telemetry.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(
                [
                    "time_s",
                    "stage",
                    "object_x",
                    "object_y",
                    "object_z",
                    "switch_rad",
                    "hand_object_contacts",
                    "max_motor_torque_Nm",
                ]
            )
            writer.writerows(self.rows)

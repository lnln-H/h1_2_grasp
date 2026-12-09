"""Run a workbench task through the environment and configured viewer."""

import csv
import json
import os
import sys
import time

import numpy as np
from omegaconf import OmegaConf

from h1_2_wbc.configuration import timing
from h1_2_wbc.simulation.envs.interaction import WorkbenchState, hand_object_contacts
from h1_2_wbc.paths import PROJECT_DIR


class WorkbenchSimulation:
    """Own the environment, task lifecycle, viewer and experiment outputs."""

    def __init__(self, config, task_factory):
        timing(config)
        if config.run.seconds <= 0 or config.run.log_hz <= 0:
            raise ValueError("run.seconds and run.log_hz must be positive")
        if config.run.episodes <= 0 or config.run.episode_pause < 0:
            raise ValueError("run.episodes must be positive and run.episode_pause non-negative")
        if (config.run.headless or not config.viewer.enabled) and sys.platform.startswith("linux"):
            os.environ.setdefault("MUJOCO_GL", "egl")
        self.config, self.task_factory = config, task_factory
        self.output = PROJECT_DIR / config.run.output_dir
        self.output.mkdir(parents=True, exist_ok=True)
        OmegaConf.save(config, self.output / "config.yaml", resolve=True)
        self.episode_checkpoint = None
        if config.run.get("checkpoint_each_episode", False):
            self.episode_checkpoint = self.output / "episodes.jsonl"
            self.episode_checkpoint.write_text("")
        self.env = self.viewer = self.recorder = None
        self.ros_wrapper = None
        self.render_sensors = (
            not (config.run.headless or not config.viewer.enabled)
            if config.run.render_sensors is None else bool(config.run.render_sensors)
        )
        self.task = self.state = None
        self.rows, self.last_log = [], -1.0
        self.attempt_row_start = 0
        self._sensor_warning_shown = False
        self.start_wall = None
        self.rng = np.random.default_rng(config.run.seed)
        self.episode = 0
        self.episodes = []
        self.episode_start_wall = None
        self.pause_until = 0.0

    def __enter__(self):
        from h1_2_wbc.simulation.envs.workbench import WorkbenchEnvironment

        self.env = WorkbenchEnvironment(config=self.config)
        if self.config.perception.pose_tracker.enabled:
            from h1_2_wbc.simulation.perception.pose_tracker import PoseTrackerBridge
            self.ros_wrapper = PoseTrackerBridge(
                self.config.perception, self.env.vision,
                record_frames=bool(self.config.task.get('pose_debug', False)),
            )
        self.start_wall = time.monotonic()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        try:
            try:
                if self.recorder is not None:
                    self.recorder.close()
            finally:
                if self.viewer is not None:
                    self.viewer.close()
        finally:
            close_task = getattr(self.task, "close", None)
            if close_task is not None:
                close_task()
            if self.ros_wrapper is not None:
                self.ros_wrapper.close()
            if self.env is not None:
                self.env.close()

    def make_task(self, *, sample_attempt=None):
        """Reset the physical state and recreate the task."""
        previous = self.task
        self.task = self.task_factory(self.env.model, self.env.config, self.config)
        reuse = getattr(self.task, "reuse_resources_from", None)
        if reuse is not None and previous is not None:
            reuse(previous)
        close_task = getattr(previous, "close", None)
        if close_task is not None:
            close_task()
        if self.ros_wrapper is not None:
            self.ros_wrapper.reset()
        if sample_attempt is None:
            reset_options = self.task.reset_options(self.rng)
        else:
            reset_options = self.task.reset_options(self.rng, sample_attempt=sample_attempt)
        # The first physical reset lets the planner derive its initial posture;
        # the wrapper above alone owns the asynchronous FoundationPose reset.
        _, info = self.env.reset(options=reset_options)
        positions = self.task.initial_joint_positions(WorkbenchState(**info["state"]))
        _, info = self.env.reset(options={"joint_position": positions, **reset_options})
        self.state = WorkbenchState(**info["state"])
        self.task.reset(self.state)
        self.attempt_row_start = len(self.rows)
        self.last_log = -1.0

    def make_episode(self):
        """Start the next trial from a fresh reset; its clock restarts at zero."""
        self.episode += 1
        self.episode_start_wall = time.monotonic()
        self.pause_until = self.episode_start_wall + float(self.config.run.episode_pause)
        self.make_task()

    def _trial_over(self):
        """Report whether the current trial ended, and why."""
        if self.task.finished:
            return True, False
        limit = float(self.config.run.seconds)
        wait = float(getattr(self.task, "wait_seconds", 0.0))
        if self.task.stage == "WAIT_COMMAND":
            return False, False
        elapsed = self.env.data.time - getattr(self.task, "command_start", wait)
        return elapsed + self.env.control_dt * 0.5 >= limit, True

    def _conclude_episode(self, *, timed_out):
        """Record the finished trial so the summary can be aggregated later."""
        task = self.task
        episode = dict(self._result(), episode=self.episode, timed_out=bool(timed_out))
        episode.pop("episodes", None)
        if timed_out and not episode["reason"]:
            episode["reason"] = "Episode time limit reached"
        self.episodes.append(episode)
        if self.episode_checkpoint is not None:
            with self.episode_checkpoint.open("a") as checkpoint:
                checkpoint.write(json.dumps(episode) + "\n")
        pose_only = bool(self.config.task.get("pose_only", False))
        verdict = ("pose received" if task.success else "no pose") if pose_only else ("success" if task.success else "failed")
        end = "  (time limit)" if timed_out else ""
        print(
            f"episode {self.episode}/{self.config.run.episodes}: {verdict} in {episode['simulated_seconds']:.2f} s "
            f"[{task.stage}] {task.reason or 'ok'}{end}",
            flush=True,
        )

    def _finish_trial(self, *, timed_out):
        """Close out one trial and start the next; return False when the run is done."""
        self._record_trial_final()
        self._conclude_episode(timed_out=timed_out)
        # Interactive switch demonstrations keep the actual post-contact state.
        # Continue PD/physics and rendering without resetting joints or the rocker.
        # Only the explicit reset callback may replace this task/environment state.
        if (self.config.task.name == "switch" and self.viewer.interactive
                and self.config.run.keep_window_open):
            completed_task = self.task
            while self.viewer.is_running() and self.task is completed_task and self.task.finished:
                self._render_tick()
            return self.viewer.is_running()
        if self.ros_wrapper is not None:
            self.ros_wrapper.reset()
        if self._run_finished():
            if self.viewer.interactive and self.config.run.keep_window_open:
                self._save_results(self._result())
            return False
        self.make_episode()
        self._start_trial_recording()
        return True

    def _record_trial_final(self):
        """Write the snapshot and closing video frame of the trial that just ended."""
        if self.config.run.snapshot:
            self._save_snapshot()
        if self.recorder is not None:
            self.recorder.capture(self.task.stage, final=True)

    def _start_trial_recording(self):
        """Restart the media track so every trial gets its own video and frames."""
        if self.recorder is not None:
            self.recorder.end_episode()
            self.recorder.start_episode(self.episode, self.task.stage)

    def _reset_for_key(self):
        """R restarts the running trial, or starts the next one once it has ended.

        Restarting keeps the trial number, so a flaky trial can be watched
        again without consuming a slot in run.episodes.
        """
        over, _ = self._trial_over()
        if over or self.episode >= self.config.run.episodes:
            self.make_episode()
            self._start_trial_recording()
        else:
            self.make_task()
            self.pause_until = 0.0

    def _pausing(self):
        """Hold the fresh reset state briefly before the next trial starts."""
        if self.episode <= 1:
            return False
        return time.monotonic() < self.pause_until

    def _advance(self):
        """Advance the task and physics by one control step, then log it."""
        if not self.task.finished:
            self._update_sensors()
        # Keep calling the task after DONE/FAILED so long-running interactive
        # sessions can maintain grasps and update their controller state.
        action = self.task.act(self.state)
        motion = getattr(self.task, "motion", None)
        self.env.reaching_active = bool(
            motion is not None and (motion.arm_goal is not None or motion.arm_joint_goal is not None)
        )
        if getattr(self.task, "reset_pose_tracker_requested", False):
            if self.ros_wrapper is not None:
                self.ros_wrapper.reset()
            self.task.reset_pose_tracker_requested = False
        should_resample = getattr(self.task, "should_resample", None)
        if should_resample is not None and should_resample():
            attempt = self.task.object_sample_attempts
            print(f"trial {self.episode}: rejected sample {attempt} after standing: {self.task.reason}", flush=True)
            # Telemetry uses the simulation clock of the final attempt.
            del self.rows[self.attempt_row_start:]
            self.make_task(sample_attempt=attempt + 1)
            return
        stance_target = getattr(self.task, "stance_target", None)
        if stance_target is not None:
            self.env.place_standing_robot(stance_target)
            self.task.stance_target = None
        _, _, _, _, info = self.env.step(action)
        self.state = WorkbenchState(**info["state"])
        if self.ros_wrapper is not None:
            # env.step() returns its own legacy RGB-D observation cache. It is
            # not the ROS service result and must never flow back into vision
            # planning on an iteration without a new camera request.
            from dataclasses import replace
            self.state = replace(self.state, object_observation=None)
            self.env.observation = None
        self._log_state()

    def _update_sensors(self):
        """Feed the task camera data when it asks for it and rendering is available."""
        detect, force = self.task.camera_request(self.state)
        if detect is None:
            return
        if self.render_sensors:
            if self.ros_wrapper is not None and detect == 'object':
                from dataclasses import replace
                # Render pixels without running the legacy 3-D estimator.
                self.env.render_camera(force)
                self.state = self.env.observe()
                diagnostic_truth = None
                if self.config.task.get('pose_only', False) and self.config.task.get('pose_debug', False):
                    diagnostic_truth = {
                        'position': self.state.object_position.tolist(),
                        'quaternion_wxyz': self.state.object_quaternion.tolist(),
                    }
                self.ros_wrapper.publish(self.env.last_rgb, self.env.last_depth, diagnostic_truth=diagnostic_truth)
                self.state = replace(self.state, object_observation=self.ros_wrapper.latest_observation())
                if self.config.task.get('pose_only', False) and self.config.task.get('pose_debug', False):
                    observation = self.state.object_observation
                    if observation is not None:
                        self.ros_wrapper.save_diagnostic(self.output / f'pose_debug_{self.episode:03d}', observation)
                self.env.observation = None
            else:
                self.state = self.env.observe(detect=detect, force_camera=force)
        elif not self._sensor_warning_shown:
            print(
                "Task requested camera data, but sensor rendering is disabled; "
                "set run.render_sensors=true to enable it.",
                flush=True,
            )
            self._sensor_warning_shown = True

    def _log_state(self):
        """Append one telemetry row at the configured log rate."""
        if self.state.time - self.last_log < 1 / self.config.run.log_hz - 1e-9:
            return
        self.last_log = self.state.time
        position = self.state.object_position.tolist() if self.state.object_position is not None else [None] * 3
        hand_position = self.env.data.site("grasp_site").xpos.copy()
        hand_origin = getattr(self.task, "test_lift_start_position", None)
        object_origin = getattr(self.task, "test_lift_start_object_z", None)
        self.rows.append(
            [
                self.episode,
                self.state.time,
                self.task.stage,
                *position,
                self.state.switch_angle,
                len(hand_object_contacts(self.state.contacts)),
                float(np.max(np.abs(self.state.torque))),
                *hand_position.tolist(),
                None if hand_origin is None else float(hand_position[2] - hand_origin[2]),
                None if object_origin is None or position[2] is None else float(position[2] - object_origin),
            ]
        )

    def _render_tick(self, *, paused=False):
        """Present one frame, holding real time only while the viewer is interactive."""
        tick_wall = time.monotonic()
        self.viewer.process_actions()
        self.viewer.next_frame()
        if not paused and self.viewer.should_step():
            self._advance()
            self._capture_frame()
        self.viewer.render()
        if self.viewer.interactive and (paused or self.config.run.realtime):
            interval = 1 / self.config.viewer.render_hz if paused else self.env.control_dt
            delay = interval - (time.monotonic() - tick_wall)
            if delay > 0:
                time.sleep(delay)

    def _capture_frame(self):
        """Feed the video track one control step of imagery."""
        if self.recorder is not None:
            self.recorder.capture(self.task.stage, advance_dt=self.env.control_dt)

    def simulate(self):
        """Run trials back to back until the last one ends or the window closes."""
        from h1_2_wbc.simulation.apps.workbench_viewer import create_workbench_viewer

        if self.task is None:
            raise RuntimeError("Call make_task() before simulate()")
        if not self.episode:
            # The caller already reset the model once; number that trial.
            self.episode = 1
            self.episode_start_wall = time.monotonic()
        run = self.config.run
        self.viewer = create_workbench_viewer(
            self.config,
            self.env,
            lambda: (self.task, self.episode),
            self._reset_for_key,
            lambda closure: self.task.set_hand(closure),
        )
        if run.capture.video or run.capture.final_frame or run.capture.stage_frames:
            from h1_2_wbc.simulation.apps.workbench_recorder import WorkbenchRecorder

            self.recorder = WorkbenchRecorder(self.config, self.env, self.output)
            self.recorder.start_episode(self.episode, self.task.stage)
        while self.viewer.is_running():
            over, timed_out = self._trial_over()
            if over:
                if not self._finish_trial(timed_out=timed_out):
                    if not (self.viewer.interactive and run.keep_window_open):
                        break
                    # A completed trial keeps its final pose while the viewer
                    # continues polling input. R starts a new trial.
                    finished_episode = self.episode
                    while self.episode == finished_episode and self.viewer.is_running():
                        self._render_tick(paused=True)
                continue
            self._render_tick(paused=self._pausing())
        return self._finalize()

    def _run_finished(self):
        """Report whether the current trial is the last scheduled trial."""
        return self.episode >= self.config.run.episodes

    def _finalize(self):
        """Release media and write the results of whatever trials were recorded."""
        if self.recorder is not None:
            self.recorder.close()
            self.recorder = None
        result = self._result()
        self._save_results(result)
        print(json.dumps(result, indent=2))
        self._check_required_success(result)
        return result

    def _check_required_success(self, result):
        """Turn an unsuccessful run into a non-zero exit when the config asks for it."""
        if not self.config.run.require_success:
            return
        if "episodes" in result:
            # Several trials: fail only when none of them succeeded.
            if not result["episodes_succeeded"]:
                raise RuntimeError(
                    f"{self.config.task.name} did not succeed in any of {result['episodes_run']} episodes"
                )
        elif not (self.task.finished and self.task.success):
            raise RuntimeError(f"{self.config.task.name} did not succeed: {self.task.stage}: {self.task.reason}")

    def _save_snapshot(self):
        import cv2

        from h1_2_wbc.simulation.apps.display import camera_overlay

        self.env.render_camera(True)
        cv2.imwrite(str(self.output / "wrist.png"), camera_overlay(self.env, self.task.stage, self.viewer.is_paused()))

    def _result(self):
        """Metrics of the current trial, plus a summary once there is more than one."""
        env, task, cfg = self.env, self.task, self.config
        result = dict(
            task=cfg.task.name,
            experiment_mode="pose_only" if cfg.task.get("pose_only", False) else "grasp",
            grasp_attempted=not bool(cfg.task.get("pose_only", False)),
            backend="newton.solvers.SolverMuJoCo",
            use_mujoco_cpu=True,
            simulated_seconds=float(env.data.time),
            physics_hz=cfg.simulation.physics_hz,
            control_hz=cfg.simulation.control_hz,
            render_sensors=self.render_sensors,
            physics_steps=env.physics_steps,
            control_steps=env.control_steps,
            wall_seconds=time.monotonic() - (self.episode_start_wall or self.start_wall),
            base_fixed=not cfg.simulation.robot.floating_base,
            gravity=list(cfg.simulation.gravity),
            stage=task.stage,
            finished=task.finished,
            success=task.success,
            reason=task.reason,
            events=task.events,
        )
        result.update(task.result_details(self.state))
        if self.episodes:
            # _conclude_episode records every trial, including the last one.
            succeeded = sum(1 for e in self.episodes if e["success"])
            result["episodes"] = list(self.episodes)
            result["episode"] = self.episode
            result["episode_count"] = cfg.run.episodes
            result["episodes_run"] = len(self.episodes)
            result["episodes_finished"] = sum(1 for e in self.episodes if e["finished"])
            result["episodes_succeeded"] = succeeded
            result["episodes_timed_out"] = sum(1 for e in self.episodes if e["timed_out"])
            result["success_rate"] = succeeded / cfg.run.episodes
            result["total_physics_steps"] = int(sum(e["physics_steps"] for e in self.episodes))
        return result

    def _save_results(self, result):
        episodes = result.get("episodes")
        if episodes:
            (self.output / "episodes.json").write_text(json.dumps(episodes, indent=2))
        (self.output / "last_run.json").write_text(json.dumps(result, indent=2))
        with (self.output / "telemetry.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(
                [
                    "episode",
                    "time_s",
                    "stage",
                    "object_x",
                    "object_y",
                    "object_z",
                    "switch_rad",
                    "hand_object_contacts",
                    "max_motor_torque_Nm",
                    "hand_x",
                    "hand_y",
                    "hand_z",
                    "test_lift_hand_rise_m",
                    "test_lift_object_rise_m",
                ]
            )
            writer.writerows(self.rows)

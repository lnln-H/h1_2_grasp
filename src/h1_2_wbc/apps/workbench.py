"""Hydra entry point for XML grasp/switch scenes using Newton SolverMuJoCo."""

import csv
import json
import os
import sys
import time

import hydra
import numpy as np
from omegaconf import OmegaConf

from h1_2_wbc.configuration import CONFIG_DIR, timing
from h1_2_wbc.paths import PROJECT_DIR


def run_experiment(config):
    timing(config)
    run, task_cfg = config.run, config.task
    if run.seconds <= 0 or run.log_hz <= 0:
        raise ValueError("run.seconds and run.log_hz must be positive")
    if run.headless and sys.platform.startswith("linux"):
        os.environ.setdefault("MUJOCO_GL", "egl")
    import cv2
    import mujoco
    import mujoco.viewer

    from h1_2_wbc.runtime.workbench import Workbench
    from h1_2_wbc.tasks.wall_switch import SwitchTask
    from h1_2_wbc.tasks.workbench_grasp import GraspTask

    from .display import camera_overlay, configure_overview

    output = PROJECT_DIR / run.output_dir
    output.mkdir(parents=True, exist_ok=True)
    OmegaConf.save(config, output / "config.yaml", resolve=True)
    w = Workbench(config=config)
    viewer = None
    paused = False
    keys, rows = [], []
    start_wall, last_log, last_ui = time.monotonic(), -1.0, -1.0

    def make_task():
        return SwitchTask(w, on=task_cfg.desired_on) if task_cfg.name == "switch" else GraspTask(w)

    try:
        task = make_task()
        if not run.headless:
            viewer = mujoco.viewer.launch_passive(w.model, w.data, key_callback=keys.append)
            configure_overview(viewer.cam)
            print("SPACE: pause | R: reset scene/task | O/C: open/close | ESC: close viewer", flush=True)
        while w.data.time + w.env.control_dt * 0.5 < run.seconds:
            if viewer is not None and not viewer.is_running():
                break
            tick_wall = time.monotonic()
            while keys:
                key = keys.pop(0)
                if key == ord("R"):
                    w.reset()
                    task = make_task()
                    paused, last_log = False, -1.0
                elif key == ord("O"):
                    w.set_hand(0)
                elif key == ord("C"):
                    w.set_hand(1)
                elif key == 32:
                    paused = not paused
            if not paused:
                if not task.finished:
                    task.tick()
                w.step()
                if w.data.time - last_log >= 1 / run.log_hz - 1e-9:
                    last_log = w.data.time
                    position = w.data.xpos[w.object_body].tolist() if w.object_body is not None else [None] * 3
                    rows.append(
                        [
                            w.data.time,
                            task.stage,
                            *position,
                            float(w.data.qpos[w.switch_q]) if w.switch_q is not None else None,
                            len(w.hand_contacts()),
                            float(np.max(np.abs(w.data.ctrl))),
                        ]
                    )
            now = time.monotonic()
            if viewer is not None and now - last_ui >= 1 / config.simulation.render_hz:
                last_ui = now
                if run.camera_window:
                    w.render_camera()
                    cv2.imshow("H1-2 wrist RGB-D", camera_overlay(w, task.stage, paused))
                    cv2.waitKey(1)
                viewer.sync()
            if task.finished and run.stop_on_completion:
                break
            if not run.headless and run.realtime:
                delay = w.env.control_dt - (time.monotonic() - tick_wall)
                if delay > 0:
                    time.sleep(delay)
        if run.snapshot:
            w.render_camera(True)
            cv2.imwrite(str(output / "wrist.png"), camera_overlay(w, task.stage, paused))
        result = dict(
            task=task_cfg.name,
            backend="newton.solvers.SolverMuJoCo",
            use_mujoco_cpu=True,
            simulated_seconds=float(w.data.time),
            physics_hz=config.simulation.physics_hz,
            control_hz=config.simulation.control_hz,
            physics_steps=w.env.physics_steps,
            control_steps=w.env.control_steps,
            wall_seconds=time.monotonic() - start_wall,
            base_fixed=not config.simulation.robot.floating_base,
            gravity=list(config.simulation.gravity),
            stage=task.stage,
            finished=task.finished,
            success=task.success,
            reason=task.reason,
            events=task.events,
        )
        if isinstance(task, SwitchTask):
            result.update(
                switch_on=w.switch_state,
                switch_angle=float(w.data.qpos[w.switch_q]),
                visual_verified=task.visual_verified,
                index_contact=task.index_contact,
            )
        else:
            result.update(
                object_position=w.data.xpos[w.object_body].tolist(),
                lift_height_m=float(w.data.xpos[w.object_body, 2] - task.initial_object_z),
            )
        (output / "last_run.json").write_text(json.dumps(result, indent=2))
        with (output / "telemetry.csv").open("w", newline="") as file:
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
            writer.writerows(rows)
        print(json.dumps(result, indent=2))
        if run.require_success and not (task.finished and task.success):
            raise RuntimeError(f"{task_cfg.name} did not succeed: {task.stage}: {task.reason}")
        return result
    finally:
        if viewer:
            viewer.close()
        w.close()
        if not run.headless and run.camera_window:
            cv2.destroyAllWindows()


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="config")
def cli(config):
    run_experiment(config)


if __name__ == "__main__":
    cli()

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

    from h1_2_wbc.runtime.workbench import Workbench
    from h1_2_wbc.tasks.wall_switch import SwitchTask
    from h1_2_wbc.tasks.workbench_grasp import GraspTask

    from .display import camera_overlay

    output = PROJECT_DIR / run.output_dir
    output.mkdir(parents=True, exist_ok=True)
    OmegaConf.save(config, output / "config.yaml", resolve=True)
    w = Workbench(config=config)
    viewer = None
    keys, rows = [], []
    start_wall, last_log, last_ui = time.monotonic(), -1.0, -1.0

    def make_task():
        return SwitchTask(w, on=task_cfg.desired_on) if task_cfg.name == "switch" else GraspTask(w)

    try:
        task = make_task()
        if not run.headless:
            import newton.viewer
            import pyglet
            import warp as wp

            from .contact_visualization import solver_contact_display

            viewer = newton.viewer.ViewerGL(width=1360, height=980)
            viewer.renderer.set_title("H1-2 manipulation | Newton ViewerGL")
            viewer.set_model(w.env.newton_model)
            viewer.show_contacts = run.show_contacts
            contact_display = solver_contact_display(viewer, w.env.solver, config.simulation.contact_visualization)
            viewer.set_camera(wp.vec3(2.0, -2.0, 1.8))
            viewer.camera.look_at((0.25, -0.08, 1.0))
            w.env.apply_external_forces = viewer.apply_forces
            viewer.renderer.register_key_press(
                lambda symbol, modifiers: (
                    keys.append(symbol) if not viewer.gui or not viewer.gui.is_keyboard_capturing() else None
                )
            )
            viewer.set_reset_callback(lambda: keys.append(pyglet.window.key.R))

            def draw_task(imgui):
                imgui.separator()
                imgui.text(f"Task: {task_cfg.name} / {task.stage}")
                imgui.text(f"Time: {w.data.time:.2f} s")
                if imgui.button("Reset [R]"):
                    keys.append(pyglet.window.key.R)
                if imgui.button("Open hand [O]"):
                    keys.append(pyglet.window.key.O)
                imgui.same_line()
                if imgui.button("Close hand [C]"):
                    keys.append(pyglet.window.key.C)
                if task.finished:
                    imgui.text_wrapped(task.reason or ("Task succeeded" if task.success else "Task failed"))

            viewer.register_ui_callback(draw_task)
            print("SPACE: pause | R: reset scene/task | O/C: open/close | ESC: close viewer", flush=True)
        while w.data.time + w.env.control_dt * 0.5 < run.seconds:
            if viewer is not None and not viewer.is_running():
                break
            tick_wall = time.monotonic()
            while keys:
                key = keys.pop(0)
                if key == pyglet.window.key.R:
                    w.reset()
                    task = make_task()
                    viewer._paused = False
                    last_log = -1.0
                elif key == pyglet.window.key.O:
                    w.set_hand(0)
                elif key == pyglet.window.key.C:
                    w.set_hand(1)
            if viewer is None or viewer.should_step():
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
                # MuJoCo's offscreen RGB-D sensor uses a separate GL context.
                # Restore the ViewerGL context after any task camera capture.
                viewer.renderer.window.switch_to()
                if run.camera_window:
                    if w.last_rgb is not None:
                        viewer.log_image(
                            "Wrist RGB-D",
                            cv2.cvtColor(camera_overlay(w, task.stage, viewer.is_paused()), cv2.COLOR_BGR2RGB),
                        )
                viewer.begin_frame(float(w.data.time))
                viewer.log_state(w.env.state_0)
                contact_display.draw(w.env.state_0)
                viewer.end_frame()
            if task.finished and run.stop_on_completion:
                break
            if not run.headless and run.realtime:
                delay = w.env.control_dt - (time.monotonic() - tick_wall)
                if delay > 0:
                    time.sleep(delay)
        if run.snapshot:
            w.render_camera(True)
            cv2.imwrite(
                str(output / "wrist.png"), camera_overlay(w, task.stage, viewer.is_paused() if viewer else False)
            )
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
            if not viewer.renderer.has_exit():
                viewer.renderer.window.switch_to()
            viewer.close()
        w.close()


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="config")
def cli(config):
    run_experiment(config)


if __name__ == "__main__":
    cli()

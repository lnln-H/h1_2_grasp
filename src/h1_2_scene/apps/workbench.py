"""Full H1-2 wrist vision workbench application."""

import argparse
import csv
import json
import os
import sys
import time
from pathlib import Path

from h1_2_scene.paths import PROJECT_DIR as ROOT


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=["manual", "grasp", "switch-on", "switch-off"], default="manual")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--seconds", type=float, default=35)
    parser.add_argument("--snapshot", action="store_true")
    parser.add_argument("--no-camera-window", action="store_true")
    return parser.parse_args(argv)


def main(args=None):
    args = args if args is not None else parse_args()
    if args.headless and sys.platform.startswith("linux"):
        os.environ.setdefault("MUJOCO_GL", "egl")
    import cv2
    import mujoco
    import mujoco.viewer
    import numpy as np

    from h1_2_scene.runtime.workbench import Workbench
    from h1_2_scene.tasks.wall_switch import SwitchTask
    from h1_2_scene.tasks.workbench_grasp import GraspTask

    from .display import camera_overlay, configure_overview

    if Path("/usr/share/fonts/truetype/dejavu").exists():
        os.environ["QT_QPA_FONTDIR"] = "/usr/share/fonts/truetype/dejavu"
    w = Workbench()
    output = ROOT / "outputs"
    output.mkdir(exist_ok=True)
    task = None
    paused = False
    keys = []
    viewer = None
    start_wall = time.monotonic()
    last_ui = -1.0
    last_log = -1.0
    rows = []

    def start_task(name):
        if name == "grasp":
            return GraspTask(w)
        if name.startswith("switch"):
            return SwitchTask(w, on=name == "switch-on")
        return None

    if args.task == "switch-off":
        # Test fixture starts in the opposite detent. No state writes in task.
        w.data.qpos[w.switch_q] = 0.28
        w.switch_state = True
        mujoco.mj_forward(w.model, w.data)
    task = start_task(args.task)
    try:
        if not args.headless:
            viewer = mujoco.viewer.launch_passive(w.model, w.data, key_callback=lambda key: keys.append(key))
            configure_overview(viewer.cam)
            print("G: grasp | B: switch ON | N: switch OFF | O/C: open/close | R: reset | SPACE: pause", flush=True)
        while (viewer is None or viewer.is_running()) and (not args.headless or w.data.time < args.seconds):
            tick_wall = time.monotonic()
            while keys:
                key = keys.pop(0)
                if key in (ord("G"), ord("B"), ord("N")):
                    name = {ord("G"): "grasp", ord("B"): "switch-on", ord("N"): "switch-off"}[key]
                    if task and not task.finished:
                        print("Task running; R resets the scene before starting another task.")
                    else:
                        task = start_task(name)
                elif key == ord("R"):
                    w.reset()
                    task = None
                    last_log = -1.0
                    paused = False
                elif key == ord("O"):
                    w.set_hand(0)
                elif key == ord("C"):
                    w.set_hand(1)
                elif key == 32:
                    paused = not paused
            if not paused:
                if task and not task.finished:
                    task.tick()
                w.step()
            if w.data.time - last_log >= 0.05:
                last_log = w.data.time
                rows.append(
                    [
                        round(w.data.time, 4),
                        task.stage if task else "MANUAL",
                        *w.data.xpos[w.object_body].tolist(),
                        float(w.data.qpos[w.switch_q]),
                        len(w.hand_contacts()),
                        float(np.max(np.abs(w.data.ctrl))),
                    ]
                )
            now = time.monotonic()
            if not args.headless and now - last_ui > 1 / 30:
                last_ui = now
                rgb = w.render_camera()
                if rgb is not None and not args.no_camera_window:
                    image = camera_overlay(w, task.stage if task else "MANUAL: B=ON N=OFF G=grasp", paused)
                    cv2.imshow("H1-2 - Wrist RGB-D | use keys in MuJoCo window", image)
                    cv2.waitKey(1)
                viewer.sync()
            if not args.headless:
                delay = w.model.opt.timestep - (time.monotonic() - tick_wall)
                if delay > 0:
                    time.sleep(delay)
            elif task and task.finished:
                break
        if args.snapshot:
            w.render_camera(True)
            cv2.imwrite(str(output / "wrist.png"), camera_overlay(w, task.stage if task else "MANUAL"))
            renderer = mujoco.Renderer(w.model, height=720, width=960)
            cam = mujoco.MjvCamera()
            configure_overview(cam)
            renderer.update_scene(w.data, camera=cam)
            cv2.imwrite(str(output / "overview.png"), cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR))
            renderer.close()
        task_name = (
            "grasp"
            if isinstance(task, GraspTask)
            else ("switch-on" if task.on else "switch-off")
            if isinstance(task, SwitchTask)
            else "manual"
        )
        result = dict(
            task=task_name,
            simulated_seconds=round(w.data.time, 3),
            wall_seconds=round(time.monotonic() - start_wall, 2),
            full_robot=True,
            base_fixed=True,
            object_attached=False,
            stage=task.stage if task else "MANUAL",
            success=task.success if task else None,
            reason=task.reason if task else "",
            object_position=w.data.xpos[w.object_body].tolist(),
            switch_angle=float(w.data.qpos[w.switch_q]),
            switch_on=w.switch_state,
            events=task.events if task else [],
        )
        if isinstance(task, SwitchTask):
            result.update(
                visual_verified=task.visual_verified,
                index_contact=task.index_contact,
                detected_switch_center=task.detected_center.tolist() if task.detected_center is not None else None,
            )
        result["robot_model"] = w.config["robot_model"]
        (output / "last_run.json").write_text(json.dumps(result, indent=2))
        with (output / "telemetry.csv").open("w", newline="") as f:
            writer = csv.writer(f)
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
        return result
    finally:
        if viewer:
            viewer.close()
        w.close()
        if not args.headless and not args.no_camera_window:
            cv2.destroyAllWindows()


def cli():
    args = parse_args()
    result = main(args)
    if args.headless and args.task != "manual" and not (result["success"] and result["stage"] == "DONE"):
        raise SystemExit(1)


if __name__ == "__main__":
    cli()

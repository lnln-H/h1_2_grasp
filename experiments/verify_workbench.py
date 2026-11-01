"""H1-2 acceptance: real wrist RGB-D localization, contact, visual state, grasp."""

import os
import sys

if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")
import argparse
import json
import sys

import cv2
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from h1_2_wbc.apps.display import camera_overlay, configure_overview
from h1_2_wbc.paths import PROJECT_DIR as ROOT
from h1_2_wbc.runtime.workbench import Workbench
from h1_2_wbc.tasks.wall_switch import SwitchTask
from h1_2_wbc.tasks.workbench_grasp import GraspTask


def capture(w, stem, detail=False):
    w.render_camera(True)
    cv2.imwrite(str(ROOT / f"outputs/{stem}_wrist.png"), camera_overlay(w, stem.upper()))
    r = mujoco.Renderer(w.model, height=720, width=960)
    try:
        camera = mujoco.MjvCamera()
        configure_overview(camera)
        if detail:
            camera.lookat[:] = [0.53, -0.18, 1.28]
            camera.distance, camera.azimuth, camera.elevation = 0.85, 65, -12
        r.update_scene(w.data, camera=camera)
        cv2.imwrite(str(ROOT / f"outputs/{stem}.png"), cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR))
    finally:
        r.close()


def panel_truth(w):
    body = w.model.body("switch_panel").id
    rotation = w.data.xmat[body].reshape(3, 3)
    return w.data.xpos[body] + rotation @ np.array([0.0, 0.0, 0.005]), rotation @ np.array([0.0, 0.0, 1.0])


def verify_switches(w):
    panel = w.model.body("switch_panel").id
    base_pos = w.model.body_pos[panel].copy()
    base_quat = w.model.body_quat[panel].copy()
    runs = []
    cases = [
        ("default", [0.0, 0.0, 0.0], 0.0),
        ("shift_up_left", [0.0, 0.035, 0.025], 0.0),
        ("shift_down_right", [-0.015, -0.03, -0.025], 0.0),
        ("tilted_plane", [-0.01, 0.02, 0.015], 0.07),
    ]
    try:
        for name, offset, yaw in cases:
            w.model.body_pos[panel] = base_pos + offset
            rot = Rotation.from_rotvec([0, 0, yaw]) * Rotation.from_quat(base_quat[[1, 2, 3, 0]])
            w.model.body_quat[panel] = rot.as_quat()[[3, 0, 1, 2]]
            w.reset()
            for on in [True, False]:
                task = SwitchTask(w, on)
                deadline = w.data.time + 25
                max_angle, normal_error = 0.0, 0.0
                saved = False
                while w.data.time < deadline and not task.finished:
                    task.tick()
                    w.step()
                    assert np.isfinite(w.data.qpos).all()
                    max_angle = max(max_angle, abs(float(w.data.qpos[w.switch_q])))
                    if name == "default" and on and task.stage == "ALIGN_SWITCH" and not saved:
                        capture(w, "h1_wall_switch")
                        saved = True
                center, normal = panel_truth(w)
                error = (
                    float(np.linalg.norm(task.detected_center - center))
                    if task.detected_center is not None
                    else float("inf")
                )
                if task.normal is not None:
                    normal_error = float(np.arccos(np.clip(task.normal @ normal, -1.0, 1.0)))
                assert task.finished and task.success, f"{name} {on}: {task.reason}"
                assert task.visual_verified and task.index_contact
                assert w.switch_state == on
                assert error < 0.008, f"Position error {error}"
                assert normal_error < 0.04, f"Normal error {normal_error}"
                assert max_angle < 0.34, f"Stop penetration {max_angle}"
                runs.append(
                    dict(
                        case=name,
                        target_on=on,
                        success=True,
                        visual_verified=True,
                        index_contact=True,
                        position_error_m=error,
                        normal_error_rad=normal_error,
                        max_abs_angle_rad=max_angle,
                    )
                )
                if name == "default":
                    capture(w, "h1_switch_on" if on else "h1_switch_off", detail=True)
    finally:
        w.model.body_pos[panel] = base_pos
        w.model.body_quat[panel] = base_quat
        w.reset()
    # Without the visual appearance cue, the robot must not enter PRESS.
    base = w.model.geom("switch_base").id
    rgba = w.model.geom_rgba[base].copy()
    try:
        w.model.geom_rgba[base] = [0.3, 0.3, 0.3, 1.0]
        task = SwitchTask(w, True)
        while w.data.time < 10 and not task.finished:
            task.tick()
            w.step()
        assert task.finished and not task.success
        assert task.detected_center is None and not task.had_contact
        assert all(event["stage"] != "PRESS" for event in task.events)
    finally:
        w.model.geom_rgba[base] = rgba
        w.reset()
    return dict(runs=runs, no_visual_target_prevents_press=True)


def verify_grasp(w):
    w.reset()
    task = GraspTask(w)
    max_height, hold_frames = w.config["table_height"] + 0.02, 0
    saved = False
    while w.data.time < 40 and not task.finished:
        task.tick()
        w.step()
        assert np.isfinite(w.data.qpos).all()
        max_height = max(max_height, float(w.data.xpos[w.object_body, 2]))
        if task.stage == "HOLD" and w.opposing_contacts():
            hold_frames += 1
            if not saved:
                capture(w, "h1_grasp_full")
                saved = True
    assert task.finished and task.success, f"Grasp failed: {task.reason}"
    assert abs(w.data.xpos[w.object_body, 2] - (w.config["table_height"] + 0.02)) < 0.005
    return dict(
        success=True,
        max_object_center_height_m=max_height,
        opposing_contact_hold_seconds=hold_frames * 0.002,
        object_attached=False,
        events=task.events,
    )


def run(switch_only=False):
    (ROOT / "outputs").mkdir(exist_ok=True)
    w = Workbench()
    try:
        for name in [
            "pelvis",
            "torso_link",
            "left_ankle_roll_link",
            "right_ankle_roll_link",
            "left_base_link",
            "right_base_link",
        ]:
            assert w.model.body(name).id > 0
        free = np.flatnonzero(w.model.jnt_type == mujoco.mjtJoint.mjJNT_FREE)
        assert {w.model.joint(int(j)).name for j in free} == {"floating_base_joint", "object_free"}
        assert w.model.nu == 39 and w.model.neq == 12
        assert not np.any(w.model.eq_type == mujoco.mjtEq.mjEQ_WELD)
        results = dict(robot_model="H1-2", full_robot=True, fixed_base=False, active_channels=39, mimic_constraints=12)
        results["wall_switch"] = verify_switches(w)
        if not switch_only:
            results["grasp"] = verify_grasp(w)
        filename = "switch_verification.json" if switch_only else "verification.json"
        (ROOT / f"outputs/{filename}").write_text(json.dumps(results, indent=2))
        print(json.dumps(results, indent=2))
        print("PASS: H1-2 wrist vision, wall switch ON/OFF, shifted targets and missing-target guard")
    finally:
        w.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--switch-only", action="store_true")
    run(p.parse_args().switch_only)

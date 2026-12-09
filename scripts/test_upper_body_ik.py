#!/usr/bin/env python3
"""Test and replay block poses with the saved right-palm grasp.

The input poses use metres and wxyz quaternions. The target frame defaults to
the fixed pelvis; set its extrinsics with --target-frame-xyz-m and
--target-frame-rpy-deg. The pregrasp uses nullspace posture control and seeds
the final grasp solve. Torso yaw is limited to ±30 degrees unless --fixed-waist
is used. The palm target uses the smaller rotation from the seed palm pose
among the block's two local-Z grasp symmetries.
Without sampling, the test returns 1 if any stage misses 2 cm or 15 degrees.

With --sample-count, sample upright block poses and physically test close,
lift, and hold for the trials that pass both IK stages.
Use --replay-results to play a saved results.json, with --failed-only to
limit playback to cases that failed IK or the lift test.
"""

import argparse
import json
from pathlib import Path
import shutil
import subprocess
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from omegaconf import OmegaConf

from h1_2_wbc.configuration import CONFIG_DIR
from h1_2_wbc.kinematics.upper_body_ik import (
    ELBOW_MAX_RAD,
    NULLSPACE_GAIN,
    ORIENTATION_SCALE_M_PER_RAD,
    ORIENTATION_TOL_DEG,
    POSITION_TOL_M,
    RIGHT_SHOULDER_ROLL_RANGE_RAD,
    WAIST_YAW_LIMIT_RAD,
    UpperBodyIK,
)
from h1_2_wbc.models import robot_xml_tree
from h1_2_wbc.objects import load_object
from h1_2_wbc.paths import OUTPUT_DIR, PROJECT_DIR
from h1_2_wbc.poses import load_grasp_pose, quaternion_multiply
from h1_2_wbc.transforms import quat_matrix, rpy_quat


TARGETS = (
    ((0.50717, -0.10608, -0.20392), (-0.637225, -0.169605, 0.178346, 0.730323)),
    ((0.52742, -0.11929, -0.20206), (0.742052, 0.121256, 0.095163, 0.65238)),
    ((0.54076, -0.10777, -0.21331), (-0.582444, -0.30916, 0.338704, 0.671163)),
    ((0.49623, -0.11744, -0.21764), (0.695485, 0.285739, 0.240066, 0.614022)),
)
OBJECT_ASSET = "paperbox_100"
BLOCK_SIZE_M = np.array(load_object(OBJECT_ASSET).size_m)
PALM = "right_palm_force_sensor"
Z_GRASP_SYMMETRIES = ((0, (1, 0, 0, 0)), (180, (0, 0, 0, 1)))
WORKSPACE_MIN = (0.30, -0.50, -0.05, -180.0)
WORKSPACE_MAX = (0.60, 0.10, 0.05, 180.0)
FPS = 30
STAGE_SECONDS = 3
WIDTH, HEIGHT = 960, 720


def xml_vector(values):
    return " ".join(map(str, values))


def add_axes(body, length, radius, alpha=1.0):
    for axis, color in zip(np.eye(3), ((1, 0.20, 0.20), (0.21, 1, 0.45), (0.23, 0.56, 1))):
        ET.SubElement(
            body, "geom", type="capsule", size=str(radius),
            fromto=xml_vector([0, 0, 0, *(axis * length)]),
            rgba=xml_vector([*color, alpha]), contype="0", conaffinity="0", density="0",
        )


def make_scene(*, allow_waist=False):
    root = robot_xml_tree()
    root.set("model", "h1_2_upper_body_ik_demo")
    world = root.find("worldbody")
    pelvis = world.find("body[@name='pelvis']")
    pelvis.remove(pelvis.find("freejoint"))
    if allow_waist:
        waist = pelvis.find(".//joint[@name='torso_joint']")
        low, high = map(float, waist.get("range").split())
        waist.set("range", xml_vector([max(low, -WAIST_YAW_LIMIT_RAD), min(high, WAIST_YAW_LIMIT_RAD)]))
    shoulder_roll = pelvis.find(".//joint[@name='right_shoulder_roll_joint']")
    low, high = map(float, shoulder_roll.get("range").split())
    minimum, maximum = RIGHT_SHOULDER_ROLL_RANGE_RAD
    shoulder_roll.set("range", xml_vector([max(low, minimum), min(high, maximum)]))
    for side in ("left", "right"):
        elbow = pelvis.find(f".//joint[@name='{side}_elbow_joint']")
        low, high = map(float, elbow.get("range").split())
        elbow.set("range", xml_vector([low, min(high, ELBOW_MAX_RAD)]))
    # Visual scene only. A fixed block and the playback poses have no contact forces.
    root.find("option").set("gravity", "0 0 0")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth=str(WIDTH), offheight=str(HEIGHT))
    ET.SubElement(visual, "headlight", ambient=".45 .45 .45", diffuse=".65 .65 .65", specular=".15 .15 .15")
    assets = root.find("asset")
    ET.SubElement(
        assets, "texture", type="skybox", builtin="gradient",
        rgb1=".21 .29 .39", rgb2=".07 .11 .18", width="128", height="128",
    )
    for geom in pelvis.iter("geom"):
        if geom.get("class") == "robot_visual" and geom.get("rgba") == "0.1 0.1 0.1 1":
            geom.set("rgba", ".24 .27 .33 1")
    ET.SubElement(world, "light", pos="1 -2 3", dir="-.2 .4 -1", directional="true")
    ET.SubElement(world, "geom", type="plane", name="floor", size="0 0 .1", rgba=".23 .28 .34 1")

    block = ET.SubElement(world, "body", name="ik_block", mocap="true")
    ET.SubElement(
        block, "geom", name="ik_block_geom", type="box", size=xml_vector(BLOCK_SIZE_M / 2),
        rgba=".98 .55 .16 .64", contype="0", conaffinity="0",
    )
    add_axes(block, 0.117, 0.003)
    goal = ET.SubElement(world, "body", name="palm_target", mocap="true")
    ET.SubElement(
        goal, "geom", type="sphere", size=".012", rgba="1 .95 .72 .48",
        contype="0", conaffinity="0",
    )
    add_axes(goal, 0.095, 0.0024, 0.55)
    add_axes(world.find(f".//body[@name='{PALM}']"), 0.062, 0.0045)
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def initial_qpos(model, grasp):
    qpos = model.qpos0.copy()
    joints = OmegaConf.load(CONFIG_DIR / "controller/pd.yaml").initial_arm
    for name, value in {**joints, **grasp.closed_fingers}.items():
        joint = model.joint(name)
        qpos[joint.qposadr[0]] = np.clip(value, *joint.range)
    # In kinematic playback the integrator never applies the FTP equalities.
    # Evaluate the same polynomial transmissions in model order.
    for eq in range(model.neq):
        if model.eq_type[eq] == mujoco.mjtEq.mjEQ_JOINT:
            follower = model.jnt_qposadr[model.eq_obj1id[eq]]
            driver = model.jnt_qposadr[model.eq_obj2id[eq]]
            coefficients = model.eq_data[eq, :5]
            relative_driver = qpos[driver] - model.qpos0[driver]
            qpos[follower] = model.qpos0[follower] + np.polynomial.polynomial.polyval(relative_driver, coefficients)
    return qpos


def describe_stage(ik, index, stage, result, palm_position, palm_q):
    ik.data.qpos[:] = result.qpos
    mujoco.mj_kinematics(ik.model, ik.data)
    actual = ik.data.body(PALM)
    pos_mm = float(result.position_error_m[0] * 1000)
    rot_deg = float(np.rad2deg(result.orientation_error_rad[0]))
    solve_ms = result.solve_time_s * 1000
    print(f"Target {index} {stage}: {result.status:15s} {pos_mm:8.3f} mm {rot_deg:8.3f} deg "
          f"({result.iterations} iterations, {result.nullspace_steps} accepted nullspace steps, "
          f"{solve_ms:.3f} ms)")
    return {
        "status": result.status,
        "iterations": result.iterations,
        "nullspace_steps": result.nullspace_steps,
        "solve_time_ms": solve_ms,
        "position_error_mm": pos_mm,
        "orientation_error_deg": rot_deg,
        "palm_target_world_position_m": palm_position.tolist(),
        "palm_target_world_quaternion_wxyz": palm_q.tolist(),
        "palm_actual_world_position_m": actual.xpos.tolist(),
        "palm_actual_world_quaternion_wxyz": actual.xquat.tolist(),
        "upper_body_joints_rad": dict(zip(ik.joint_names, result.qpos[ik.qpos_ids].tolist())),
        "qpos": result.qpos.tolist(),
    }


def choose_grasp(block_position, block_q, grasp, seed_palm_q, symmetry):
    branches = Z_GRASP_SYMMETRIES if symmetry else Z_GRASP_SYMMETRIES[:1]
    candidates = []
    for angle, x_rotation in branches:
        grasp_frame_q = quaternion_multiply(block_q, x_rotation)
        palm_q = quaternion_multiply(grasp_frame_q, grasp.wrist_quaternion_in_object)
        palm_position = block_position + quat_matrix(grasp_frame_q) @ grasp.wrist_position_in_object
        rotation_deg = float(np.rad2deg(2 * np.arccos(np.clip(abs(seed_palm_q @ palm_q), 0.0, 1.0))))
        candidates.append((rotation_deg, angle, palm_position, palm_q))
    chosen = min(candidates, key=lambda candidate: candidate[0])
    return chosen, {str(angle): rotation_deg for rotation_deg, angle, _, _ in candidates}


def solve_cases(
    model, seed, grasp, frame_xyz, frame_rpy_deg, pregrasp_offset_m, targets=TARGETS, *,
    allow_waist=False, grasp_symmetry=True, orientation_scale=ORIENTATION_SCALE_M_PER_RAD,
):
    ik = UpperBodyIK(model, allow_waist=allow_waist)
    ik.data.qpos[:] = seed
    mujoco.mj_kinematics(model, ik.data)
    seed_palm_q = ik.data.body(PALM).xquat.copy()
    pelvis = ik.data.body("pelvis")
    frame_rot = quat_matrix(pelvis.xquat)
    origin = pelvis.xpos.copy() + frame_rot @ frame_xyz
    frame_q = quaternion_multiply(pelvis.xquat, rpy_quat(np.deg2rad(frame_rpy_deg)))
    frame_rot = quat_matrix(frame_q)
    cases = []
    for index, (position, quaternion) in enumerate(targets, 1):
        block_position = origin + frame_rot @ position
        block_q = quaternion_multiply(frame_q, quaternion)
        chosen, candidate_angles = choose_grasp(block_position, block_q, grasp, seed_palm_q, grasp_symmetry)
        rotation_deg, symmetry_deg, palm_position, palm_q = chosen
        if grasp_symmetry:
            print(f"Target {index} selected local Z {symmetry_deg} deg ({rotation_deg:.2f} deg from seed palm)")
        pregrasp_position = palm_position + pregrasp_offset_m
        pregrasp = ik.solve(
            seed, [pregrasp_position], [palm_q], posture_qpos=seed, orientation_scale_m=orientation_scale,
        )
        pregrasp_report = describe_stage(ik, index, "pregrasp", pregrasp, pregrasp_position, palm_q)
        result = ik.solve(pregrasp.qpos, [palm_position], [palm_q], orientation_scale_m=orientation_scale)
        cases.append({
            "index": index,
            "block_target_position_m": list(position),
            "block_target_quaternion_wxyz": list(quaternion),
            "block_world_position_m": block_position.tolist(),
            "block_world_quaternion_wxyz": block_q.tolist(),
            "grasp_symmetry_local_z_deg": symmetry_deg,
            "grasp_candidate_rotation_from_seed_deg": candidate_angles,
            "pregrasp": pregrasp_report,
            **describe_stage(ik, index, "grasp", result, palm_position, palm_q),
        })
    return cases


def sampled_targets(count, seed):
    samples = np.random.default_rng(seed).uniform(WORKSPACE_MIN, WORKSPACE_MAX, size=(count, 4))
    targets = [(sample[:3], rpy_quat([0.0, 0.0, np.deg2rad(sample[3])])) for sample in samples]
    return targets, samples[:, 3]


def both_ik_stages_pass(case):
    return case["pregrasp"]["status"] == case["status"] == "converged"


def case_failed(case):
    lift = case.get("lift_test")
    return not both_ik_stages_pass(case) or (lift is not None and not lift["success"])


def check_sample_lifts(model, grasp, cases):
    """Run the hand editor's physical grasp test from the achieved hand pose."""
    from h1_2_wbc.simulation.runtime.hand_editor import GraspEditor

    editor = GraspEditor(object_asset=OBJECT_ASSET)
    data = mujoco.MjData(model)
    arm_hand = data.body("right_base_link")
    settings = editor.settings.task
    duration = settings.close_seconds + settings.lift_seconds + settings.hold_seconds
    for case in cases:
        case["lift_test"] = None
        if not both_ik_stages_pass(case):
            continue

        editor.reset()
        data.qpos[:] = case["qpos"]
        mujoco.mj_kinematics(model, data)
        block_q = np.asarray(case["block_world_quaternion_wxyz"])
        # Put the block on the editor's floor while preserving the achieved
        # hand pose relative to the block and its orientation under gravity.
        half_height = np.abs(quat_matrix(block_q)[2]) @ (BLOCK_SIZE_M / 2)
        block_position = np.array([0.13, 0.0, half_height])
        editor.position[:] = arm_hand.xpos + block_position - case["block_world_position_m"]
        editor.quaternion[:] = arm_hand.xquat
        editor.data.qpos[editor.block_adr : editor.block_adr + 3] = block_position
        editor.data.qpos[editor.block_adr + 3 : editor.block_adr + 7] = block_q
        for i, name in enumerate(editor.joint_names):
            if name in grasp.open_fingers:
                editor.targets[i] = np.clip(grasp.open_fingers[name], *editor.limits[i])
        editor.start_grasp_test()
        editor.tick(duration + editor.model.opt.timestep)
        if editor.grasp_result is None:
            raise RuntimeError(f"Lift test did not finish for target {case['index']}")
        case["lift_test"] = editor.grasp_result


def summarize_sample(cases):
    tested = [case for case in cases if case["lift_test"] is not None]
    return {
        "total": len(cases),
        "pregrasp_ik_pass": sum(case["pregrasp"]["status"] == "converged" for case in cases),
        "grasp_ik_pass": sum(case["status"] == "converged" for case in cases),
        "both_ik_stages_pass": sum(both_ik_stages_pass(case) for case in cases),
        "physics_lift_tested": len(tested),
        "physics_lift_pass": sum(case["lift_test"]["success"] for case in tested),
    }


def summarize_solve_times(cases):
    pregrasp = np.array([c["pregrasp"]["solve_time_ms"] for c in cases])
    grasp = np.array([c["solve_time_ms"] for c in cases])
    timings = {}
    for phase, values in (("pregrasp", pregrasp), ("grasp", grasp), ("all", np.r_[pregrasp, grasp])):
        timings[phase] = {
            "count": len(values),
            "min_ms": float(values.min()),
            "mean_ms": float(values.mean()),
            "median_ms": float(np.median(values)),
            "p95_ms": float(np.percentile(values, 95)),
            "max_ms": float(values.max()),
            "total_ms": float(values.sum()),
        }
    return timings


def preview_cases(cases):
    """Show available outcomes and include both symmetry branches when selected."""
    lift_pass = [c for c in cases if c["lift_test"] and c["lift_test"]["success"]]
    lift_fail = [c for c in cases if c["lift_test"] and not c["lift_test"]["success"]]
    ik_fail = [c for c in cases if c["lift_test"] is None]
    groups = (lift_pass, lift_fail, ik_fail)
    selected = [group[0] for group in groups if group]
    seen_branches = {case["grasp_symmetry_local_z_deg"] for case in selected}
    for case in cases:
        branch = case["grasp_symmetry_local_z_deg"]
        if branch not in seen_branches:
            selected.append(case)
            seen_branches.add(branch)
    selected_indices = {case["index"] for case in selected}
    selected.extend(case for group in groups for case in group if case["index"] not in selected_indices)
    return selected[:4]


def playback(model, data, seed, cases, *, speed=1.0):
    """Replay pregrasp and grasp from the same seed for each object pose."""
    block = model.body("ik_block").mocapid[0]
    target = model.body("palm_target").mocapid[0]
    stage_frames = STAGE_SECONDS * FPS
    frame_indices = np.linspace(0, stage_frames - 1, max(2, int(np.ceil(stage_frames / speed))))
    for case in cases:
        data.mocap_pos[block] = case["block_world_position_m"]
        data.mocap_quat[block] = case["block_world_quaternion_wxyz"]
        start = seed
        for stage in (case["pregrasp"], case):
            data.mocap_pos[target] = stage["palm_target_world_position_m"]
            data.mocap_quat[target] = stage["palm_target_world_quaternion_wxyz"]
            end = np.asarray(stage["qpos"])
            delta = end - start
            for i in frame_indices:
                s = np.clip((i / FPS - 0.2) / 2.0, 0, 1)
                data.qpos[:] = start + (s * s * (3 - 2 * s)) * delta
                mujoco.mj_forward(model, data)
                yield stage
            start = end


def display_settings():
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0.25, -0.04, 1.14]
    camera.distance = 1.88
    camera.azimuth = -125
    camera.elevation = -12
    options = mujoco.MjvOption()
    options.geomgroup[3] = 0  # Avoid drawing duplicate collision geometry.
    return camera, options


def show(model, data, seed, cases, *, speed=1.0):
    from mujoco import viewer

    camera, options = display_settings()
    with viewer.launch_passive(model, data) as window:
        with window.lock():
            window.cam.lookat[:] = camera.lookat
            window.cam.distance = camera.distance
            window.cam.azimuth = camera.azimuth
            window.cam.elevation = camera.elevation
            window.opt.geomgroup[:] = options.geomgroup
        while window.is_running():
            frame_deadline = time.monotonic()
            for number, case in enumerate(cases, 1):
                frames = playback(model, data, seed, [case], speed=speed)
                previous_stage = None
                lift = case.get("lift_test")
                lift_status = "not run" if lift is None else ("PASS" if lift["success"] else "FAIL")
                while window.is_running():
                    with window.lock():
                        stage = next(frames, None)
                    if stage is None:
                        break
                    if stage is not previous_stage:
                        phase = "Grasp" if stage is case else "Pregrasp"
                        window.set_texts((
                            None, None, f"Sample {case['index']} ({number}/{len(cases)})\n"
                            f"{phase} IK\nFinal palm error\nLift test",
                            f"\n{stage['status']}\n"
                            f"{stage['position_error_mm']:.1f} mm / {stage['orientation_error_deg']:.1f} deg\n"
                            f"{lift_status}",
                        ))
                        previous_stage = stage
                    window.sync()
                    frame_deadline += 1 / FPS
                    time.sleep(max(0.0, frame_deadline - time.monotonic()))
                if not window.is_running():
                    return


def record(model, data, seed, cases, path, *, speed=1.0):
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        raise RuntimeError("ffmpeg is required for --video")
    camera, options = display_settings()
    with mujoco.Renderer(model, height=HEIGHT, width=WIDTH) as renderer:
        with subprocess.Popen(
            [ffmpeg, "-nostdin", "-hide_banner", "-loglevel", "error", "-y",
             "-f", "rawvideo", "-pixel_format", "rgb24", "-video_size", f"{WIDTH}x{HEIGHT}",
             "-framerate", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
             "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)],
            stdin=subprocess.PIPE,
        ) as encoder:
            for _ in playback(model, data, seed, cases, speed=speed):
                renderer.update_scene(data, camera=camera, scene_option=options)
                encoder.stdin.write(renderer.render().tobytes())
            encoder.stdin.close()
            if encoder.wait() != 0:
                raise RuntimeError("ffmpeg failed to encode the MuJoCo replay")
    print(f"Video: {path}")


def main():
    global OBJECT_ASSET, BLOCK_SIZE_M
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--grasp-pose", type=Path, default=PROJECT_DIR / "grasp_poses/ftp_right_migrated.json")
    parser.add_argument("--target-frame-xyz-m", type=float, nargs=3, default=(0., 0., 0.),
                        metavar=("X", "Y", "Z"), help="Target-frame origin expressed in pelvis coordinates.")
    parser.add_argument("--target-frame-rpy-deg", type=float, nargs=3, default=(0., 0., 0.),
                        metavar=("ROLL", "PITCH", "YAW"), help="Target-frame rotation relative to the pelvis.")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--sample-count", type=int, help="Number of random poses for the workspace test.")
    source.add_argument("--replay-results", type=Path, help="Replay all cases from a saved results.json.")
    parser.add_argument("--failed-only", action="store_true", help="Replay only failed cases from --replay-results.")
    parser.add_argument("--seed", type=int, default=42, help="Random seed for --sample-count.")
    parser.add_argument("--fixed-waist", action="store_true", help="Keep the waist at the seed angle.")
    parser.add_argument("--single-grasp", action="store_true", help="Use the saved offset without grasp symmetry.")
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--view", action="store_true", help="View all cases in MuJoCo (use mjpython on macOS).")
    parser.add_argument("--video", action="store_true", help="Render an MP4 of the selected cases from --replay-results.")
    parser.add_argument("--playback-speed", type=float, default=1.0, help="Playback speed multiplier.")
    parser.add_argument("--orientation-scale", type=float, default=ORIENTATION_SCALE_M_PER_RAD,
                        help="IK orientation error scale in metres per radian.")
    parser.add_argument("--object-asset", default=OBJECT_ASSET, help="Shared assets/objects catalogue ID")
    args = parser.parse_args()
    OBJECT_ASSET = args.object_asset
    BLOCK_SIZE_M = np.array(load_object(OBJECT_ASSET).size_m)
    if not np.isfinite(args.playback_speed) or args.playback_speed <= 0:
        parser.error("--playback-speed must be positive and finite")
    if not np.isfinite(args.orientation_scale) or args.orientation_scale <= 0:
        parser.error("--orientation-scale must be positive and finite")
    if args.failed_only and not args.replay_results:
        parser.error("--failed-only requires --replay-results")

    if args.replay_results:
        saved = json.loads(args.replay_results.read_text(encoding="utf-8"))
        OBJECT_ASSET = saved.get("object_asset", OBJECT_ASSET)
        saved_object = load_object(OBJECT_ASSET)
        saved_object.require_size(saved["block_size_xyz_m"], "Replay dimensions")
        BLOCK_SIZE_M = np.array(saved_object.size_m)
        cases = saved["cases"]
        if not cases:
            parser.error("--replay-results contains no cases")
        if args.failed_only:
            cases = [case for case in cases if case_failed(case)]
            if not cases:
                print("No failed cases in the saved results.")
                return 0
        model = make_scene(allow_waist=saved.get("fixed_torso_joint_rad") is None)
        data = mujoco.MjData(model)
        seed = np.asarray(saved["pregrasp_reference_qpos"])
        selection = "failed" if args.failed_only else "saved"
        print(f"Replaying all {len(cases)} {selection} cases in order")
        if args.video:
            output_dir = args.output_dir or args.replay_results.parent
            output_dir.mkdir(parents=True, exist_ok=True)
            video_name = "failed_replay.mp4" if args.failed_only else "full_replay.mp4"
            record(model, data, seed, cases, output_dir / video_name, speed=args.playback_speed)
        if args.view or not args.video:
            show(model, data, seed, cases, speed=args.playback_speed)
        return 0

    if not np.isfinite([*args.target_frame_xyz_m, *args.target_frame_rpy_deg]).all():
        parser.error("Target frame transform must be finite")
    if args.sample_count is not None and (args.sample_count < 1 or args.seed < 0):
        parser.error("--sample-count must be positive and --seed must be nonnegative")
    allow_waist = not args.fixed_waist
    output_name = "upper_body_ik"
    if allow_waist:
        output_name += "_waist"
    if not args.single_grasp:
        output_name += "_z_symmetry"
    if args.sample_count:
        output_name += "_sample"
    output_dir = args.output_dir or OUTPUT_DIR / output_name

    grasp = load_grasp_pose(args.grasp_pose)
    if not np.allclose(grasp.object_size, BLOCK_SIZE_M, rtol=0, atol=1e-8):
        print(f"Using saved offset unchanged from {grasp.object_size * 1000} mm with the {BLOCK_SIZE_M * 1000} mm box.")
    model = make_scene(allow_waist=allow_waist)
    seed = initial_qpos(model, grasp)
    waist = model.joint("torso_joint")
    waist_seed = float(seed[waist.qposadr[0]])
    clearance = float(OmegaConf.load(CONFIG_DIR / "task/grasp.yaml").safe_transit_clearance)
    pregrasp_offset = np.array([0.0, 0.0, clearance])
    targets, yaw_deg = sampled_targets(args.sample_count, args.seed) if args.sample_count else (TARGETS, None)
    cases = solve_cases(
        model, seed, grasp, args.target_frame_xyz_m, args.target_frame_rpy_deg, pregrasp_offset, targets,
        allow_waist=allow_waist, grasp_symmetry=not args.single_grasp, orientation_scale=args.orientation_scale,
    )
    sampling = None
    preview = cases
    if yaw_deg is not None:
        for case, yaw in zip(cases, yaw_deg):
            case["block_target_yaw_deg"] = float(yaw)
        check_sample_lifts(model, grasp, cases)
        preview = preview_cases(cases)
        summary = summarize_sample(cases)
        sampling = {
            "seed": args.seed,
            "bounds_order": ["x_m", "y_m", "z_m", "yaw_deg"],
            "bounds_min": WORKSPACE_MIN,
            "bounds_max": WORKSPACE_MAX,
            "preview_case_indices": [case["index"] for case in preview],
            **summary,
        }
        print(f"Both IK stages passed: {summary['both_ik_stages_pass']}/{len(cases)}")
        print(f"Physical lift passed: {summary['physics_lift_pass']}/{len(cases)} overall "
              f"({summary['physics_lift_tested']} lift tests run)")
    output_dir.mkdir(parents=True, exist_ok=True)
    report = output_dir / "results.json"
    report.write_text(json.dumps({
        "target_frame_in_pelvis_xyz_m": args.target_frame_xyz_m,
        "target_frame_in_pelvis_rpy_deg": args.target_frame_rpy_deg,
        "object_asset": OBJECT_ASSET,
        "block_size_xyz_m": BLOCK_SIZE_M.tolist(),
        "fixed_torso_joint_rad": None if allow_waist else waist_seed,
        "torso_joint_limits_rad": waist.range.tolist() if allow_waist else [waist_seed, waist_seed],
        "ik_position_tolerance_m": POSITION_TOL_M,
        "ik_orientation_tolerance_deg": ORIENTATION_TOL_DEG,
        "ik_orientation_scale_m_per_rad": args.orientation_scale,
        "right_shoulder_roll_limits_rad": model.joint("right_shoulder_roll_joint").range.tolist(),
        "elbow_joint_limits_rad": {
            side: model.joint(f"{side}_elbow_joint").range.tolist()
            for side in ("left", "right")
        },
        "grasp_pose": str(args.grasp_pose.resolve()),
        "grasp_template_block_size_xyz_m": grasp.object_size.tolist(),
        "palm_in_block_position_m": grasp.wrist_position_in_object.tolist(),
        "palm_in_block_quaternion_wxyz": grasp.wrist_quaternion_in_object.tolist(),
        "grasp_symmetry_local_z_candidates_deg": [0] if args.single_grasp else [0, 180],
        "pregrasp_world_offset_m": pregrasp_offset.tolist(),
        "pregrasp_nullspace_gain": NULLSPACE_GAIN,
        "pregrasp_reference_qpos": seed.tolist(),
        "ik_solve_timing_ms": summarize_solve_times(cases),
        "playback_stage_seconds": STAGE_SECONDS,
        "sampling": sampling,
        "cases": cases,
    }, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Results: {report}")
    data = mujoco.MjData(model)
    if args.video:
        record(model, data, seed, preview, output_dir / "replay.mp4", speed=args.playback_speed)
    if args.view:
        show(model, data, seed, cases, speed=args.playback_speed)
    return 0 if args.sample_count or all(map(both_ik_stages_pass, cases)) else 1


if __name__ == "__main__":
    raise SystemExit(main())

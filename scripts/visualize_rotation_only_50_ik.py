#!/usr/bin/env python3
"""Visualize 50 fixed-pelvis paperbox IK cases; kinematic only, never commands hardware."""
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace

import mujoco
import mujoco.viewer
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from h1_2_wbc.configuration import load_config
from h1_2_wbc.model_builders.scene import build_scene
from h1_2_wbc.simulation.tasks.grasp.task import GraspTask
from h1_2_wbc.transforms import pose_matrix
from h1_2_wbc.planning.grasp.selection import mirrored_left_hand_rotation
from h1_2_wbc.planning.grasp.geometry import above_object_target
from visualize_fixed_ik_ghost import visual_mesh_ids


def pose(data, name):
    b = data.body(name)
    return pose_matrix(b.xmat.reshape(3, 3), b.xpos)


def main():
    cfg = load_config(config_name='paperbox_upper_body_foundationpose', overrides=[
        'simulation.robot.floating_base=false', 'controller.standing.enabled=false',
        'controller.ik.method=foot_cartesian', 'controller.ik.allow_waist=true',
        'controller.ik.cartesian_linear_speed=0.05', 'controller.ik.cartesian_angular_speed=0.35',
        'task.curobo_elbow_path=false',
        'task.execute_unconverged_ik=false'])
    with tempfile.TemporaryDirectory(prefix='paperbox_50_ik_') as directory:
        scene, meta = build_scene(cfg, directory)
        model = mujoco.MjModel.from_xml_path(str(scene))
        task = GraspTask(model, meta, cfg)
        motion = task.motion
        data = mujoco.MjData(model)
        initial = model.qpos0.copy()
        objadr = int(model.joint('object_free').qposadr[0])
        for name, value in cfg.controller.initial_arm.items():
            initial[int(model.joint(name).qposadr[0])] = float(value)
        initial[objadr:objadr+7] = [float(cfg.scene.robot_position[0])+.425, float(cfg.scene.robot_position[1])-.20, .8025, 1, 0, 0, 0]
        data.qpos[:] = initial
        mujoco.mj_forward(model, data)
        motion.data.qpos[:] = initial
        mujoco.mj_forward(model, motion.data)
        motion.hold_current()
        task.saved_pose_candidates = task._load_pose_candidates()
        task.vision_localization = True
        task.vision_retry_events = []
        task.grasp_candidate_diagnostics = []
        obj = initial[objadr:objadr+3].copy()
        objq = initial[objadr+3:objadr+7].copy()
        reference_rotation = mirrored_left_hand_rotation(motion)
        candidates = list(task.saved_pose_candidates)
        # 10 x 5 cell centres of the configured pelvis-relative sample rectangle.
        center = np.asarray(cfg.task.object_xy_region.center, dtype=float)
        ext = np.asarray(cfg.task.object_xy_region.half_extents, dtype=float)
        xs = np.linspace(center[0]-ext[0], center[0]+ext[0], 10, endpoint=False)+ext[0]/10
        ys = np.linspace(center[1]-ext[1], center[1]+ext[1], 5, endpoint=False)+ext[1]/5
        offsets = [np.array([x-center[0], y-center[1], 0.]) for y in ys for x in xs]
        rng = np.random.default_rng(20261214)
        yaws = rng.uniform(-np.pi, np.pi, len(offsets))
        rotations = [Rotation.from_euler('z', yaw).as_matrix() for yaw in yaws]
        selected = []
        for off, yaw, box_rot in zip(offsets, yaws, rotations):
            position = obj + off
            quat = Rotation.from_matrix(box_rot).as_quat()[[3, 0, 1, 2]]
            state = SimpleNamespace(object_position=position, object_quaternion=quat, time=0.)
            options = []
            before_select = motion.ik.solve_calls
            for path, saved_pose, limit, offset, bias, thumb in candidates:
                for axis, symmetry_angle, grasp_pos, grasp_rotation in task._candidate_grasps(state, saved_pose, offset):
                    delta = Rotation.from_matrix(reference_rotation.T @ grasp_rotation).magnitude()
                    if np.isfinite(delta):
                        options.append((delta, path, saved_pose, grasp_pos.copy(), grasp_rotation.copy()))
            if not options:
                raise RuntimeError('No finite grasp orientation candidate')
            _, path, saved_pose, grasp_pos, grasp_rotation = min(options, key=lambda item: item[0])
            if motion.ik.solve_calls != before_select:
                raise RuntimeError('Candidate selection unexpectedly called IK')
            taught = saved_pose.pregrasp_for(grasp_pos, grasp_rotation)
            if taught is None:
                pregrasp = above_object_target(grasp_pos, quat, position,
                    clearance=cfg.task.safe_transit_clearance,
                    retreat=float(cfg.task.get('above_object_x_retreat_m', 0.)))
                pregrasp_rotation = grasp_rotation
            else:
                pregrasp, pregrasp_rotation = taught
            selected.append((pregrasp, pregrasp_rotation, grasp_pos, grasp_rotation))
        points = [grasp for _, _, grasp, _ in selected]
        hand_body = model.body('right_base_link').id
        hand_geoms = []
        for geom_id in range(model.ngeom):
            body = int(model.geom_bodyid[geom_id])
            while body and body != hand_body:
                body = int(model.body_parentid[body])
            if body == hand_body and model.geom_group[geom_id] == 1:
                hand_geoms.append(geom_id)
        render_ids = visual_mesh_ids(model, data, hand_geoms)

        def update_ghost(window, target_position, target_rotation):
            site = data.site('grasp_site')
            delta = target_rotation @ site.xmat.reshape(3, 3).T
            for j, geom_id in enumerate(hand_geoms, start=len(points)):
                pos = target_position + delta @ (data.geom_xpos[geom_id] - site.xpos)
                rotation = delta @ data.geom_xmat[geom_id].reshape(3, 3)
                ghost = window.user_scn.geoms[j]
                mujoco.mjv_initGeom(ghost, int(model.geom_type[geom_id]), model.geom_size[geom_id],
                                   pos, rotation.ravel(), np.array([0., .9, 1., .42], dtype=np.float32))
                ghost.dataid = render_ids[geom_id]
            window.user_scn.ngeom = len(points) + len(hand_geoms)
        print('50 tests: sample rectangle cell centres; random full-circle yaw seed=20261214; full-rotation selection per point, no candidate IK.', flush=True)
        print('Fixed pelvis, ideal tracking. Green: both errors <=10 mm and <=5 deg; red: other; yellow: pending.', flush=True)
        with mujoco.viewer.launch_passive(model, data) as window:
            with window.lock():
                window.cam.lookat[:] = [0.04, -.2, .95]
                window.cam.distance = 2.1
                window.cam.azimuth = 135
                window.cam.elevation = -24
                window.opt.geomgroup[3] = 0
                for i, point in enumerate(points):
                    mujoco.mjv_initGeom(window.user_scn.geoms[i], mujoco.mjtGeom.mjGEOM_SPHERE,
                        np.array([.008, 0., 0.]), point, np.eye(3).ravel(),
                        np.array([1., .8, .05, .75], dtype=np.float32))
                update_ghost(window, data.site('grasp_site').xpos.copy(), data.site('grasp_site').xmat.reshape(3, 3).copy())
            window.sync()
            passed = failed = 0
            results = []
            for i, (off, yaw, box_rot) in enumerate(zip(offsets, yaws, rotations)):
                if not window.is_running(): break
                qpos = initial.copy()
                qpos[objadr:objadr+3] = obj + off
                qpos[objadr+3:objadr+7] = Rotation.from_matrix(box_rot).as_quat()[[3, 0, 1, 2]]
                data.qpos[:] = qpos
                mujoco.mj_forward(model, data)
                motion.data.qpos[:] = qpos
                mujoco.mj_forward(model, motion.data)
                motion.hold_current()
                outcome = None
                phase_errors = []
                pre, pre_rot, grasp, grasp_rot = selected[i]
                for stage, goal, rot in (('pregrasp', pre, pre_rot), ('grasp', grasp, grasp_rot)):
                    motion.move(goal, rotation=rot, orientation_site=True, posture_reference=None, ik_stage='approach' if stage == 'pregrasp' else 'grasp')
                    hold_steps = 0
                    for step in range(2000):
                        if not window.is_running(): break
                        motion.data.qpos[:] = qpos
                        mujoco.mj_forward(model, motion.data)
                        try:
                            motion.action()
                        except RuntimeError as error:
                            outcome = str(error)
                            break
                        qpos[motion.ik.qadr] = motion.target[motion.ik_joints]
                        data.qpos[:] = qpos
                        mujoco.mj_forward(model, data)
                        error = np.linalg.norm(data.site('grasp_site').xpos-goal)
                        angle = Rotation.from_matrix(rot @ data.site('grasp_site').xmat.reshape(3,3).T).magnitude()
                        if step % 8 == 0:
                            waypoint, waypoint_rotation = motion._cartesian_segment.pose(motion._cartesian_phase)
                            with window.lock():
                                update_ghost(window, waypoint, waypoint_rotation)
                            window.set_texts((None, None, f'Fixed-pelvis IK {i+1}/50: {stage}\nWithin threshold {passed}  Outside {failed}',
                                              f'Position {error*1000:.1f} mm; orientation {np.degrees(angle):.1f} deg' ))
                            window.sync()
                        if motion._foot_cartesian_final_target_ready:
                            hold_steps += 1
                        else:
                            hold_steps = 0
                        # Continue solving at the same target for 4 s of 50 Hz
                        # control cycles; wall time depends on solver speed.
                        if hold_steps >= 4 * int(cfg.simulation.control_hz):
                            break
                    else:
                        outcome = f'step limit; error={error:.4f} m'
                    if outcome or not window.is_running(): break
                    phase_errors.append((float(error)*1000, float(np.degrees(angle))))
                if not window.is_running(): break
                ok = outcome is None and len(phase_errors) == 2 and all(p <= 10. and r <= 5. for p, r in phase_errors)
                passed += int(ok)
                failed += int(not ok)
                results.append({'index': i+1, 'object_pelvis_xy': [float(center[0]+off[0]),float(center[1]+off[1])],
                                'yaw_deg': float(np.degrees(yaw)),
                                'within_threshold': ok, 'pregrasp_error': phase_errors[0] if phase_errors else None, 'grasp_error': phase_errors[1] if len(phase_errors) > 1 else None, 'reason': outcome})
                with window.lock():
                    window.user_scn.geoms[i].rgba[:] = ([.15, .95, .25, .95] if ok else [1., .1, .1, .95])
                print(f'[{i+1:02}/50] {"PASS" if ok else "FAIL"}: box pelvis XY={results[-1]["object_pelvis_xy"]} yaw={np.degrees(yaw):.1f} deg'+f' errors(mm,deg)={phase_errors}'+(' '+outcome if outcome else ''), flush=True)
                window.set_texts((None, None, f'Fixed-pelvis IK {i+1}/50\nWithin threshold {passed}  Outside {failed}',
                                  'Green: both stages <=10 mm, <=5 deg; red: outside'))
                window.sync()
            print(f'Complete: {passed} passed, {failed} failed. Window remains open.', flush=True)
            while window.is_running():
                window.sync()
                time.sleep(.05)
        task.close()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Standalone standing-policy physics and 50 IK targets; no vision or hardware."""
import sys
import time
from pathlib import Path
from types import SimpleNamespace
import mujoco
import mujoco.viewer
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from h1_2_wbc.configuration import load_config
from h1_2_wbc.simulation.envs.workbench import WorkbenchEnvironment
from h1_2_wbc.simulation.tasks.grasp.task import GraspTask


def main():
    cfg = load_config(config_name='paperbox_upper_body_foundationpose', overrides=[
        'simulation.robot.floating_base=true', 'controller.standing.enabled=true',
        'controller.ik.method=foot_cartesian', 'controller.ik.allow_waist=true',
        'controller.ik.cartesian_linear_speed=0.05', 'controller.ik.cartesian_angular_speed=0.35',
        'task.curobo_elbow_path=false', 'task.execute_unconverged_ik=false',
        'perception.pose_tracker.enabled=false', 'run.output_dir=/tmp/h1_standing_ik_view'])
    env = WorkbenchEnvironment(cfg)
    task = None
    try:
        model, data = env.model, env.data
        initial = data.qpos[env._qadr].copy()
        for name, value in cfg.controller.initial_arm.items():
            initial[env.actuator_names.index(name)] = float(value)
        box_z = float(model.qpos0[env.object_q+2])
        table_z = float(model.geom('tabletop').pos[2]+model.geom('tabletop').size[2])
        if abs(table_z-.75) > 1e-8 or abs(box_z-(table_z+model.geom('object_geom').size[2])) > 1e-8:
            raise ValueError('Expected tabletop at 0.75 m and box resting on it')
        center = np.asarray(cfg.task.object_xy_region.center, dtype=float)
        extent = np.asarray(cfg.task.object_xy_region.half_extents, dtype=float)
        root_start = model.qpos0[model.joint('floating_base_joint').qposadr[0]:][:3].copy()
        box_center = np.r_[root_start[:2]+center, box_z]
        def reset_at(offset, yaw):
            quat = Rotation.from_euler('z', yaw).as_quat()[[3,0,1,2]]
            env.reset(options={'joint_position': initial, 'object_position': box_center+offset,
                               'object_quaternion': quat})
            env.reaching_active = True
            s = env.observe()
            hold = {'joint_position': s.joint_position.copy(), 'hand_position': s.hand_position.copy()}
            for _ in range(100):
                env.step(hold)
            if data.body('pelvis').xpos[2] < .65:
                raise RuntimeError('Standing policy did not maintain upright pelvis during settle')
        reset_at(np.zeros(3), 0.)
        task = GraspTask(model, env.config, cfg)
        motion = task.motion
        state = env.observe()
        motion.update(state)
        motion.hold_current()
        task.saved_pose_candidates = task._load_pose_candidates()
        task.vision_localization = True
        task.vision_retry_events = []
        task.grasp_candidate_diagnostics = []
        obj = state.object_position.copy()
        objq = state.object_quaternion.copy()
        task._select_saved_pose(SimpleNamespace(object_position=obj, object_quaternion=objq, time=state.time))
        task.planning_object_position, task.planning_object_quaternion = obj, objq
        task._configure_saved_geometry()
        pre, grasp = task.above_object.copy(), task.grasp.copy()
        pre_rot = getattr(task, 'pregrasp_rotation', task.grasp_rotation).copy()
        grasp_rot = task.grasp_rotation.copy()
        refs = task.saved_arm_plan[0].copy()
        xs = np.linspace(center[0]-extent[0], center[0]+extent[0], 10, endpoint=False)+extent[0]/10
        ys = np.linspace(center[1]-extent[1], center[1]+extent[1], 5, endpoint=False)+extent[1]/5
        offsets = [np.array([x-center[0], y-center[1], 0.]) for y in ys for x in xs]
        rng = np.random.default_rng(20261214)
        yaws = rng.uniform(-np.pi, np.pi, len(offsets))
        rotations = [Rotation.from_euler('z', yaw).as_matrix() for yaw in yaws]
        points = [box_center+off+rot @ (grasp-obj) for off, rot in zip(offsets, rotations)]
        print(f'Standing policy active; floating pelvis; table top={table_z:.3f} m, box center={box_z:.4f} m.', flush=True)
        print('50 positions, random box yaw, one fixed selected template; green pass / red fail.', flush=True)
        with mujoco.viewer.launch_passive(model, data) as window:
            with window.lock():
                window.cam.lookat[:] = [0.04, -.2, .95]
                window.cam.distance = 2.1
                window.cam.azimuth = 135
                window.cam.elevation = -24
                window.opt.geomgroup[3] = 0
                for i, point in enumerate(points):
                    mujoco.mjv_initGeom(window.user_scn.geoms[i], mujoco.mjtGeom.mjGEOM_SPHERE,
                        np.array([.008,0.,0.]), point, np.eye(3).ravel(),
                        np.array([1.,.8,.05,.75], dtype=np.float32))
                window.user_scn.ngeom = len(points)
            window.sync()
            passed = failed = 0
            for i, (off, yaw, box_rot) in enumerate(zip(offsets, yaws, rotations)):
                if not window.is_running(): break
                with window.lock():
                    reset_at(off, yaw)
                state = env.observe()
                motion.update(state)
                motion.hold_current()
                outcome = None
                for relative, rot, ref in ((pre-obj, pre_rot, refs[0]), (grasp-obj, grasp_rot, refs[-1])):
                    goal = box_center+off+box_rot @ relative
                    goal_rot = box_rot @ rot
                    motion.move(goal, rotation=goal_rot, orientation_site=True, posture_reference=ref, ik_stage='approach')
                    hold_steps = 0
                    for step in range(900):
                        if not window.is_running(): break
                        state = env.observe()
                        motion.update(state)
                        try:
                            action = motion.action()
                            with window.lock():
                                env.step(action)
                        except RuntimeError as error:
                            outcome = str(error)
                            break
                        actual = data.site('grasp_site')
                        error = float(np.linalg.norm(actual.xpos-goal))
                        angle = Rotation.from_matrix(goal_rot @ actual.xmat.reshape(3,3).T).magnitude()
                        if data.body('pelvis').xpos[2] < .65:
                            outcome = 'standing policy lost upright posture'
                            break
                        if motion._foot_cartesian_final_target_ready and error <= .002 and angle <= np.deg2rad(1.):
                            hold_steps += 1
                        else:
                            hold_steps = 0
                        if step % 5 == 0:
                            window.set_texts((None, None, f'Standing policy IK {i+1}/50\nPass {passed}  Fail {failed}',
                                              f'Error {error*1000:.1f} mm; hold {hold_steps/50:.1f}/4 s'))
                            window.sync()
                        if hold_steps >= 200: break
                    else:
                        outcome = f'step limit; position error={error*1000:.1f} mm, orientation={np.degrees(angle):.1f} deg'
                    if outcome or not window.is_running(): break
                if not window.is_running(): break
                ok = outcome is None
                passed += int(ok)
                failed += int(not ok)
                with window.lock():
                    window.user_scn.geoms[i].rgba[:] = [.15,.95,.25,.95] if ok else [1.,.1,.1,.95]
                print(f'[{i+1:02}/50] {"PASS" if ok else "FAIL"} pelvis_XY={[round(float(center[0]+off[0]),4),round(float(center[1]+off[1]),4)]} yaw={np.degrees(yaw):.1f}'+(' '+outcome if outcome else ''), flush=True)
                window.sync()
            print(f'Finished {passed+failed}/50: {passed} pass, {failed} fail. Close window to exit.', flush=True)
            while window.is_running():
                window.sync()
                time.sleep(.05)
    finally:
        if task is not None: task.close()
        env.close()

if __name__ == '__main__':
    main()

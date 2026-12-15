#!/usr/bin/env python3
"""Visualize the actual paperbox grasp targets with idealized kinematic IK."""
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


def body_pose(data, name):
    body = data.body(name)
    return pose_matrix(body.xmat.reshape(3, 3), body.xpos)


def main():
    cfg = load_config(config_name='paperbox_upper_body_foundationpose', overrides=[
        'simulation.robot.floating_base=true', 'controller.standing.enabled=false',
        'controller.ik.method=foot_cartesian', 'controller.ik.allow_waist=true',
        'controller.ik.cartesian_linear_speed=0.05', 'controller.ik.cartesian_angular_speed=0.35',
        'task.curobo_elbow_path=false',
        'task.execute_unconverged_ik=false'])
    with tempfile.TemporaryDirectory(prefix='paperbox_ik_view_') as directory:
        scene, metadata = build_scene(cfg, directory)
        model = mujoco.MjModel.from_xml_path(str(scene))
        task = GraspTask(model, metadata, cfg)
        motion = task.motion
        data = mujoco.MjData(model)
        qpos = model.qpos0.copy()
        root = int(model.joint('floating_base_joint').qposadr[0])
        knee = int(model.joint('right_knee_joint').qposadr[0])
        for name, value in cfg.controller.initial_arm.items():
            qpos[int(model.joint(name).qposadr[0])] = float(value)
        # Paperbox sample-region centre in pelvis XY, on the simulated table.
        object_addr = int(model.joint('object_free').qposadr[0])
        qpos[object_addr:object_addr+7] = [qpos[root]+.425, qpos[root+1]-.20, .8025, 1, 0, 0, 0]
        data.qpos[:] = qpos
        mujoco.mj_forward(model, data)
        foot_anchor = body_pose(data, 'right_ankle_roll_link')
        start_knee = float(qpos[knee])
        motion.data.qpos[:] = qpos
        mujoco.mj_forward(model, motion.data)
        motion.hold_current()
        task.saved_pose_candidates = task._load_pose_candidates()
        task.vision_localization = True
        task.vision_retry_events = []
        task.grasp_candidate_diagnostics = []
        obj = qpos[object_addr:object_addr+3].copy()
        objq = qpos[object_addr+3:object_addr+7].copy()
        task._select_saved_pose(SimpleNamespace(object_position=obj, object_quaternion=objq, time=0.))
        task.planning_object_position = obj
        task.planning_object_quaternion = objq
        task._configure_saved_geometry()
        pre = task.above_object.copy()
        grasp = task.grasp.copy()
        targets = [pre, (pre + grasp) * .5, grasp]
        rotations = [getattr(task, 'pregrasp_rotation', task.grasp_rotation), task.grasp_rotation, task.grasp_rotation]
        plan = task.saved_arm_plan[0]
        references = [plan[0], plan[-1], plan[-1]]
        print('Paperbox centre pelvis XY=[0.425,-0.20] m; targets (world m):', targets, flush=True)
        print('Kinematic visualization: ideal joint tracking; not a dynamics or contact test.', flush=True)
        with mujoco.viewer.launch_passive(model, data) as window:
            with window.lock():
                window.cam.lookat[:] = [0.02, -.2, .95]
                window.cam.distance = 1.9
                window.cam.azimuth = 135
                window.cam.elevation = -18
                window.opt.geomgroup[3] = 0
                for i, point in enumerate(targets):
                    geom = window.user_scn.geoms[i]
                    mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([.012, 0., 0.]),
                                       point, np.eye(3).ravel(), np.array([1., .25 + .25*i, .05, .9], dtype=np.float32))
                window.user_scn.ngeom = len(targets)
            total = 0
            status = 'Starting'
            for target_i, (goal, rot, reference) in enumerate(zip(targets, rotations, references), 1):
                if not window.is_running(): break
                motion.move(goal, rotation=rot, orientation_site=True, posture_reference=reference, ik_stage='approach')
                for step in range(900):
                    if not window.is_running(): break
                    begin = time.monotonic()
                    qpos[knee] = start_knee + .01 * np.sin(total*.04)
                    data.qpos[:] = qpos
                    mujoco.mj_forward(model, data)
                    pelvis_foot = np.linalg.inv(body_pose(data, 'pelvis')) @ body_pose(data, 'right_ankle_roll_link')
                    pelvis = foot_anchor @ np.linalg.inv(pelvis_foot)
                    qpos[root:root+3] = pelvis[:3,3]
                    qpos[root+3:root+7] = Rotation.from_matrix(pelvis[:3,:3]).as_quat()[[3,0,1,2]]
                    motion.data.qpos[:] = qpos
                    mujoco.mj_forward(model, motion.data)
                    try:
                        motion.action()
                    except RuntimeError as error:
                        status = f'IK failed at target {target_i}: {error}'
                        print(status, flush=True)
                        break
                    qpos[motion.ik.qadr] = motion.target[motion.ik_joints]
                    with window.lock():
                        data.qpos[:] = qpos
                        mujoco.mj_forward(model, data)
                        err = np.linalg.norm(data.site('grasp_site').xpos-goal)
                    total += 1
                    status = f'Paperbox target {target_i}/3 | error {err*1000:.1f} mm | waist {np.degrees(qpos[model.joint("torso_joint").qposadr[0]]):.1f} deg'
                    window.set_texts((None, None, 'Kinematic IK only\n'+status, 'Floating pelvis; anchored right foot\nOrange dots: pregrasp / midpoint / grasp'))
                    window.sync()
                    if motion._foot_cartesian_final_target_ready and err <= .002:
                        print(status, flush=True)
                        time.sleep(1.)
                        break
                    time.sleep(max(0., .02-(time.monotonic()-begin)))
                else:
                    status = f'Target {target_i}: step limit reached'
                    print(status, flush=True)
                if 'failed' in status or 'step limit' in status: break
            print('Viewer remains open; close its window to exit.', flush=True)
            while window.is_running():
                window.set_texts((None, None, 'Kinematic IK only\n'+status, 'Close window to exit'))
                window.sync()
                time.sleep(.05)
        task.close()


if __name__ == '__main__':
    main()

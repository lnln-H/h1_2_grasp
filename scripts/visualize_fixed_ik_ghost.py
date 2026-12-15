#!/usr/bin/env python3
"""Show an interpolated target hand and fixed-pelvis IK, without grasping."""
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


def visual_mesh_ids(model, data, geom_ids):
    """Use MuJoCo's rendering IDs, which differ from model mesh IDs."""
    scene = mujoco.MjvScene(model, maxgeom=max(1000, model.ngeom * 4))
    options = mujoco.MjvOption()
    camera = mujoco.MjvCamera()
    mujoco.mjv_updateScene(model, data, options, None, camera, mujoco.mjtCatBit.mjCAT_ALL, scene)
    wanted = set(geom_ids)
    result = {}
    for i in range(scene.ngeom):
        geom = scene.geoms[i]
        if geom.objtype == mujoco.mjtObj.mjOBJ_GEOM and geom.objid in wanted:
            result[int(geom.objid)] = int(geom.dataid)
    if set(result) != wanted:
        raise RuntimeError('Could not resolve all target-hand visual mesh render IDs')
    return result


def main():
    cfg = load_config(config_name='paperbox_upper_body_foundationpose', overrides=[
        'simulation.robot.floating_base=false', 'controller.standing.enabled=false',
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
        for name, value in cfg.controller.initial_arm.items():
            qpos[int(model.joint(name).qposadr[0])] = float(value)
        # Paperbox sample-region centre in pelvis XY, on the simulated table.
        object_addr = int(model.joint('object_free').qposadr[0])
        qpos[object_addr:object_addr+7] = [float(cfg.scene.robot_position[0])+.425, float(cfg.scene.robot_position[1])-.20, .8025, 1, 0, 0, 0]
        data.qpos[:] = qpos
        mujoco.mj_forward(model, data)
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
        initial_qpos = qpos.copy()
        print('Fixed pelvis; cyan ghost = Cartesian waypoint; ideal joint tracking; no grasp or physics.', flush=True)
        hand_body = model.body('right_base_link').id
        hand_geoms = []
        for geom_id in range(model.ngeom):
            body = int(model.geom_bodyid[geom_id])
            while body and body != hand_body:
                body = int(model.body_parentid[body])
            if body == hand_body and model.geom_group[geom_id] == 1:
                hand_geoms.append(geom_id)
        if not hand_geoms:
            raise RuntimeError('No right-hand visual geoms available for the target hand')
        render_ids = visual_mesh_ids(model, data, hand_geoms)

        def update_ghost(window, target_position, target_rotation):
            # Rigidly transport the current hand shape from the actual site
            # frame to the interpolated site frame; no physics or IK changes.
            site = data.site('grasp_site')
            current_rotation = site.xmat.reshape(3, 3)
            delta = target_rotation @ current_rotation.T
            for j, geom_id in enumerate(hand_geoms, start=len(targets)):
                position = target_position + delta @ (data.geom_xpos[geom_id] - site.xpos)
                rotation = delta @ data.geom_xmat[geom_id].reshape(3, 3)
                ghost = window.user_scn.geoms[j]
                mujoco.mjv_initGeom(ghost, int(model.geom_type[geom_id]), model.geom_size[geom_id],
                                   position, rotation.ravel(), np.array([0.0, 0.9, 1.0, 0.42], dtype=np.float32))
                ghost.dataid = render_ids[geom_id]
            window.user_scn.ngeom = len(targets) + len(hand_geoms)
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
                update_ghost(window, data.site('grasp_site').xpos.copy(), data.site('grasp_site').xmat.reshape(3, 3).copy())
            total = 0
            status = 'Starting'
            while window.is_running():
                qpos[:] = initial_qpos
                motion.data.qpos[:] = qpos
                mujoco.mj_forward(model, motion.data)
                motion.hold_current()
                for target_i, (goal, rot, reference) in enumerate(zip(targets, rotations, references), 1):
                    if not window.is_running(): break
                    motion.move(goal, rotation=rot, orientation_site=True, posture_reference=reference, ik_stage='approach')
                    hold_steps = 0
                    while window.is_running():
                        if not window.is_running(): break
                        begin = time.monotonic()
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
                            waypoint, waypoint_rotation = motion._cartesian_segment.pose(motion._cartesian_phase)
                            update_ghost(window, waypoint, waypoint_rotation)
                            waypoint_err = np.linalg.norm(data.site('grasp_site').xpos-waypoint)
                            angle_err = np.degrees(Rotation.from_matrix(
                                rot @ data.site('grasp_site').xmat.reshape(3, 3).T).magnitude())
                        total += 1
                        last_solve = motion.ik.solve_history[-1]
                        status = (f'Point {target_i}/3 | waypoint error {waypoint_err*1000:.1f} mm'
                                  f' | final {err*1000:.1f} mm / {angle_err:.1f} deg'
                                  f' | IK calls {motion.ik.solve_calls} ({last_solve["status"]})')
                        window.set_texts((None, None, 'Kinematic IK only\n'+status, 'Fixed pelvis; cyan hand = interpolated target\nOrange dots: targets'))
                        window.sync()
                        if motion._foot_cartesian_final_target_ready and err <= .002:
                            hold_steps += 1
                        else:
                            hold_steps = 0
                        if hold_steps >= 200:
                            print(status, flush=True)
                            break
                        time.sleep(max(0., .02-(time.monotonic()-begin)))
                    if 'failed' in status: break
                if window.is_running():
                    print('Replaying IK trajectory; close window to exit.', flush=True)
                    time.sleep(1.)
        task.close()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Kinematic-only check of foot_cartesian IK; never sends robot commands.

A perfect position actuator is assumed. A small prescribed right-knee change
moves the floating pelvis while FK keeps the right ankle frame anchored.
This does not simulate balance, contacts, dynamics, or hardware tracking.
"""
import argparse
import json
import tempfile
from pathlib import Path
import sys

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from h1_2_wbc.configuration import load_config
from h1_2_wbc.model_builders.scene import build_scene
from h1_2_wbc.planning.motion import TaskMotion
from h1_2_wbc.transforms import pose_matrix


def body_pose(data, name):
    body = data.body(name)
    return pose_matrix(body.xmat.reshape(3, 3), body.xpos)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--point', nargs=3, action='append', type=float, metavar=('DX', 'DY', 'DZ'),
                        help='Target offset in world metres from the starting grasp site; repeatable')
    parser.add_argument('--max-steps', type=int, default=500)
    args = parser.parse_args()
    points = args.point or [[.02, 0., 0.], [.02, -.02, .01], [0., -.02, .02]]
    cfg = load_config(config_name='paperbox_upper_body_foundationpose', overrides=[
        'simulation.robot.floating_base=true', 'controller.standing.enabled=false',
        'controller.ik.method=foot_cartesian', 'controller.ik.allow_waist=true',
        'controller.ik.cartesian_linear_speed=0.05', 'controller.ik.cartesian_angular_speed=0.35',
        'task.curobo_elbow_path=false'])
    with tempfile.TemporaryDirectory(prefix='foot_ik_check_') as directory:
        scene, metadata = build_scene(cfg, directory)
        model = mujoco.MjModel.from_xml_path(str(scene))
        motion = TaskMotion(model, metadata, cfg)
        data = mujoco.MjData(model)
        qpos = model.qpos0.copy()
        root = int(model.joint('floating_base_joint').qposadr[0])
        knee = int(model.joint('right_knee_joint').qposadr[0])
        for name, value in cfg.controller.initial_arm.items():
            qpos[int(model.joint(name).qposadr[0])] = float(value)
        data.qpos[:] = qpos
        mujoco.mj_forward(model, data)
        foot_anchor = body_pose(data, 'right_ankle_roll_link')
        baseline_knee = float(qpos[knee])
        motion.data.qpos[:] = qpos
        mujoco.mj_forward(model, motion.data)
        motion.hold_current()
        start = motion.data.site('grasp_site').xpos.copy()
        rotation = motion.data.site('grasp_site').xmat.reshape(3, 3).copy()
        initial_pelvis = qpos[root:root+3].copy()
        max_step = 0.
        steps_total = 0
        results = []
        for index, offset in enumerate(points):
            goal = start + np.asarray(offset, dtype=float)
            # Same kind of endpoint posture used by grasp candidate selection.
            endpoint = motion.ik.solve_cartesian(qpos, goal, rotation, 'grasp_site', True)
            motion.move(goal, rotation=rotation, orientation_site=True, posture_reference=endpoint, ik_stage='approach')
            result = None
            for step in range(args.max_steps):
                # Change a leg coordinate and reconstruct the root from its FK,
                # exactly anchoring the right foot as the physical adapter does.
                qpos[knee] = baseline_knee + .01 * np.sin(steps_total * .04)
                data.qpos[:] = qpos
                mujoco.mj_forward(model, data)
                pelvis_foot = np.linalg.inv(body_pose(data, 'pelvis')) @ body_pose(data, 'right_ankle_roll_link')
                pelvis = foot_anchor @ np.linalg.inv(pelvis_foot)
                qpos[root:root+3] = pelvis[:3, 3]
                qpos[root+3:root+7] = Rotation.from_matrix(pelvis[:3, :3]).as_quat()[[3, 0, 1, 2]]
                motion.data.qpos[:] = qpos
                mujoco.mj_forward(model, motion.data)
                before = motion.target[motion.ik_joints].copy()
                motion.action()
                target = motion.target[motion.ik_joints].copy()
                max_step = max(max_step, float(np.max(np.abs(target-before))))
                qpos[motion.ik.qadr] = target  # idealized perfect command tracking
                data.qpos[:] = qpos
                mujoco.mj_forward(model, data)
                steps_total += 1
                error = float(np.linalg.norm(data.site('grasp_site').xpos-goal))
                angle = float(Rotation.from_matrix(rotation @ data.site('grasp_site').xmat.reshape(3,3).T).magnitude())
                if motion._foot_cartesian_final_target_ready and error <= .002 and angle <= np.deg2rad(1.):
                    result = {'point': index+1, 'offset_m': offset, 'steps': step+1,
                              'position_error_mm': round(error*1000, 3),
                              'orientation_error_deg': round(float(np.degrees(angle)), 3),
                              'waist_deg': round(float(np.degrees(qpos[model.joint('torso_joint').qposadr[0]])), 3),
                              'pelvis_shift_mm': round(float(np.linalg.norm(qpos[root:root+3]-initial_pelvis)*1000), 3),
                              'foot_error_mm': round(float(np.linalg.norm(body_pose(data, 'right_ankle_roll_link')[:3,3]-foot_anchor[:3,3])*1000), 6)}
                    break
            if result is None:
                raise RuntimeError(f'target {index+1} did not meet endpoint tolerances within {args.max_steps} steps; error={error:.5f} m')
            results.append(result)
        print(json.dumps({'mode': 'kinematic_only_ideal_tracking', 'waist_enabled': True,
                          'waist_limit_deg': list(np.degrees([motion.ik.solver.low[0], motion.ik.solver.high[0]])),
                          'max_joint_step_rad': round(max_step, 8), 'targets': results}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()

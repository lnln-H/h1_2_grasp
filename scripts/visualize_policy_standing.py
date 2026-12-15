#!/usr/bin/env python3
"""Observe the standing policy at rest, without reaching or external pushes."""
import argparse
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from h1_2_wbc.configuration import load_config
from h1_2_wbc.simulation.envs.workbench import WorkbenchEnvironment


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=0, help='Stop after this simulation time; 0 runs until closed')
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args()
    if args.headless and args.seconds <= 0:
        parser.error('--headless requires a positive --seconds')
    cfg = load_config(config_name='paperbox_upper_body_foundationpose', overrides=[
        'simulation.robot.floating_base=true', 'controller.standing.enabled=true',
        'perception.pose_tracker.enabled=false'])
    env = WorkbenchEnvironment(cfg)
    try:
        env.reset()
        model, data = env.model, env.data
        nominal = np.fromstring(env.standing_policy.metadata['default_joint_pos'], sep=',')
        if nominal.shape != (len(env.standing_policy.joint_names),) or not np.isfinite(nominal).all():
            raise ValueError('Policy default joint positions must be finite and match the joint names')
        data.qpos[env._qadr[env._standing_joints]] = nominal
        mujoco.mj_forward(model, data)
        floor = model.geom('floor').id
        feet = [model.geom(f'{side}_ankle_roll_link_collision_0').id for side in ('left', 'right')]
        distances = [mujoco.mj_geomDistance(model, data, floor, foot, 10.0, None) for foot in feet]
        root = model.joint('floating_base_joint').qposadr[0]
        data.qpos[root + 2] -= min(distances)
        mujoco.mj_forward(model, data)
        env.reset_physics()
        env.tracker.reset(data.qpos[env._qadr])
        env.reaching_active = True
        state = env.observe()
        hold = {'joint_position': state.joint_position.copy(), 'hand_position': state.hand_position.copy()}
        print(f'Policy default body pose; feet at floor; initial pelvis height={data.qpos[root + 2]:.4f} m; reaching_active=True', flush=True)

        def run(viewer=None):
            while (viewer is None or viewer.is_running()) and (args.seconds <= 0 or data.time < args.seconds):
                started = time.monotonic()
                env.step(hold)
                if viewer is not None:
                    viewer.sync()
                    time.sleep(max(0.0, env.control_dt - (time.monotonic() - started)))
            print(f'simulation time={data.time:.2f} s; pelvis height={data.qpos[root + 2]:.4f} m', flush=True)

        if args.headless:
            run()
        else:
            with mujoco.viewer.launch_passive(model, data) as viewer:
                run(viewer)
    finally:
        env.close()


if __name__ == '__main__':
    main()

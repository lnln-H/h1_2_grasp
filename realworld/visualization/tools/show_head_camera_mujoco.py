#!/usr/bin/env python3
"""Inspect the nominal H1-2 head-camera frame in an offline MuJoCo viewer."""
from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time

import mujoco
import mujoco.viewer
import numpy as np

PROJECT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(PROJECT / 'src'))
from h1_2_wbc.models import load_robot


def improve_visibility(model):
    """Brighten the viewer without changing the robot asset on disk."""
    model.vis.headlight.active = 1
    model.vis.headlight.ambient[:] = [0.75, 0.75, 0.75]
    model.vis.headlight.diffuse[:] = [0.9, 0.9, 0.9]
    model.vis.headlight.specular[:] = [0.3, 0.3, 0.3]
    # The stock visual meshes are near black, even under strong lighting.
    dark_visual = (model.geom_group == 1) & (np.max(model.geom_rgba[:, :3], axis=1) <= 0.12)
    model.geom_rgba[dark_visual, :3] = [0.38, 0.40, 0.43]


def add_marker(scene, position, rotation):
    """Mark the model origin and ROS optical axes in the passive viewer."""
    def geom(kind, size, pos, rgba):
        result = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(result, kind, np.asarray(size, dtype=float),
                            np.asarray(pos, dtype=float), np.eye(3).ravel(),
                            np.asarray(rgba, dtype=np.float32))
        scene.ngeom += 1
        return result

    geom(mujoco.mjtGeom.mjGEOM_SPHERE, [0.025, 0, 0], position, [1, .35, 0, 1])
    # The ROS camera_link axes are forward, left, up; optical axes are
    # image-right, image-down, forward. These match the control default.
    for direction, length, width, color in (
        (-rotation[:, 1], .15, .006, [1, .1, .1, 1]),
        (-rotation[:, 2], .15, .006, [.1, .4, 1, 1]),
        (rotation[:, 0], .40, .012, [.05, 1, .15, 1]),
    ):
        arrow = geom(mujoco.mjtGeom.mjGEOM_ARROW, [0, 0, 0], [0, 0, 0], color)
        mujoco.mjv_connector(arrow, mujoco.mjtGeom.mjGEOM_ARROW, width,
                             position, position + length * direction)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    model = load_robot()
    improve_visibility(model)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    body = model.body('camera_link').id
    position = data.xpos[body].copy()
    rotation = data.xmat[body].reshape(3, 3).copy()
    print('MuJoCo nominal head camera: torso_link -> camera_link', flush=True)
    print('  translation [m]:', model.body_pos[body], flush=True)
    print('  camera forward in world:', rotation[:, 0], flush=True)
    print('  orange = nominal optical origin; green = optical Z (forward); '
          'red = optical X (right); blue = optical Y (down)', flush=True)
    print('  RGB sensor offset and physical mounting error are not included. '
          'No robot connection or commands.', flush=True)
    with mujoco.viewer.launch_passive(model, data) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = [0.09, 0., 1.48]
            viewer.cam.distance = 1.35
            viewer.cam.azimuth = 135
            viewer.cam.elevation = -8
            add_marker(viewer.user_scn, position, rotation)
        while viewer.is_running():
            viewer.sync()
            time.sleep(.03)


if __name__ == '__main__':
    main()

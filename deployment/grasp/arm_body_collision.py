"""MuJoCo kinematic elbow/wrist/palm versus torso/pelvis checks.

This does not check the table, object, fingers, cables, or execute dynamics.
"""
import mujoco
import numpy as np

ARM_GEOMS = (
    'right_elbow_link_collision_0',
    'right_wrist_roll_link_collision_0', 'right_wrist_pitch_link_collision_0',
    'right_base_link_collision_0', 'right_palm_force_sensor_collision_0',
)
BODY_GEOMS = ('torso_collision', 'pelvis_collision_0')


def arm_body_pairs(model):
    pairs = []
    for arm_name in ARM_GEOMS:
        arm = model.geom(arm_name).id
        for body_name in BODY_GEOMS:
            pairs.append((arm, model.geom(body_name).id))
    return pairs


def arm_body_path_clear(model, data, qpos, qadr, arm_solutions, pairs, samples=12):
    """Check signed geometry distance at sampled arm configurations."""
    if samples < 1 or len(arm_solutions) < 2:
        raise ValueError('Arm path requires at least one segment and sample')
    for start, end in zip(arm_solutions[:-1], arm_solutions[1:]):
        for fraction in np.linspace(0., 1., samples + 1):
            data.qpos[:] = qpos
            data.qpos[qadr] = start + fraction * (end - start)
            mujoco.mj_forward(model, data)
            for arm, body in pairs:
                distance = mujoco.mj_geomDistance(model, data, arm, body, 0.01, None)
                if distance < -1e-5:
                    return False, (model.geom(arm).name, model.geom(body).name, float(distance))
    return True, None

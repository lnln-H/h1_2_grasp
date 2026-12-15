import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'realworld/grasp'))
from cartesian_torque import (
    cartesian_pd_torque, fresh_additional_torque, limit_additional_torque,
)


def test_cartesian_pd_direction_damping_and_joint_limit():
    result = cartesian_pd_torque(np.zeros(3), np.eye(3), [2., 0., 0.],
        Rotation.from_euler('z', .2).as_matrix(), np.eye(6), [0., 1., 0., 0., 0., .5],
        10., 5., 2., 1., 10.)
    np.testing.assert_allclose(result, [10., -2., 0., 0., 0., .5], atol=1e-10)


def test_cartesian_pd_rejects_nonfinite_or_invalid_rotation():
    with pytest.raises(ValueError):
        cartesian_pd_torque([np.nan, 0., 0.], np.eye(3), [0., 0., 0.], np.eye(3),
                            np.eye(6), np.zeros(6), 10., 5., 0., 0., 10.)
    with pytest.raises(ValueError):
        cartesian_pd_torque(np.zeros(3), np.diag([1., 1., -1.]), np.zeros(3), np.eye(3),
                            np.eye(6), np.zeros(6), 10., 5., 0., 0., 10.)


def test_added_torque_respects_pd_and_gravity_headroom():
    actual = limit_additional_torque(np.array([10., 10., -10.]), np.array([3., 0., 0.]),
        np.array([10., 10., 10.]), np.zeros(3), np.array([.5, 2., -2.]),
        np.zeros(3), np.zeros(3), np.full(3, 10.))
    np.testing.assert_allclose(actual, [2., 0., 0.])


def test_fresh_torque_is_dropped_when_sample_is_stale_or_missing():
    kwargs = dict(gravity=np.zeros(2), kp=np.array([10., 10.]), kd=np.zeros(2),
                  target_q=np.array([.5, 2.]), measured_q=np.zeros(2),
                  measured_dq=np.zeros(2), motor_limit=np.full(2, 10.))
    extra = np.array([1., 2.])
    np.testing.assert_allclose(
        fresh_additional_torque(extra, 10., 10.05, .1, **kwargs), [1., 0.])
    assert fresh_additional_torque(extra, 10., 10.2, .1, **kwargs) is None
    assert fresh_additional_torque(extra, 10., 9.9, .1, **kwargs) is None
    assert fresh_additional_torque(None, 10., 10., .1, **kwargs) is None
    with pytest.raises(ValueError):
        fresh_additional_torque(extra, None, 10., .1, **kwargs)
    with pytest.raises(ValueError):
        fresh_additional_torque(extra, 10., 10., 0., **kwargs)


def test_waypoint_torque_maps_relative_jacobian_to_waist_and_arm():
    import mujoco
    from types import SimpleNamespace as NS
    from h1_2_wbc.joints import JOINT_NAMES
    from task_adapter import cartesian_waypoint_torque

    model = mujoco.MjModel.from_xml_string("""
<mujoco model="torque_probe">
  <worldbody>
    <body name="pelvis" pos="0 0 1">
      <freejoint name="floating_base_joint"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
      <body name="right_ankle_roll_link" pos="0 0 -1">
        <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
      </body>
      <body name="torso_link">
        <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
        <joint name="torso_joint" type="hinge" axis="0 0 1" range="-1 1"/>
        <body name="right_arm_link">
          <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
          <joint name="right_shoulder_pitch_joint" type="hinge" axis="0 0 1" range="-1 1"/>
          <site name="grasp_site" pos="0.5 0 0"/>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>
""")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.site('grasp_site').xpos, [.5, 0., 1.])
    names = ['torso_joint', 'right_shoulder_pitch_joint']
    segment = object()
    motion = NS(
        model=model, data=data, ik_method='foot_cartesian',
        arm_goal=(np.zeros(3), np.eye(3), 'grasp_site', True),
        _clearance_route=None, _cartesian_segment=segment,
        current_cartesian_waypoint=dict(
            position=np.array([.5, .1, 1.]), rotation=np.eye(3),
            segment=segment, site_name='grasp_site', orientation_site=True),
        jids=np.array([model.joint(name).id for name in names]),
        ik_joints=np.array([0, 1]), names=names,
    )
    settings = dict(linear_stiffness=10., angular_stiffness=5.,
                    linear_damping=0., angular_damping=0., max_joint_torque=10.)
    result = cartesian_waypoint_torque(motion, settings)
    expected = np.zeros(27)
    expected[JOINT_NAMES.index('torso_joint')] = .5
    expected[JOINT_NAMES.index('right_shoulder_pitch_joint')] = .5
    np.testing.assert_allclose(result, expected, atol=1e-12)
    # The relative (planted-foot) Jacobian has zero base columns, and its
    # actuated columns equal the full floating-base site Jacobian columns.
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    footp = np.zeros((3, model.nv))
    footr = np.zeros((3, model.nv))
    mujoco.mj_jacSite(model, data, jacp, jacr, model.site('grasp_site').id)
    mujoco.mj_jacBody(model, data, footp, footr, model.body('right_ankle_roll_link').id)
    r = data.site('grasp_site').xpos - data.body('right_ankle_roll_link').xpos
    skew = np.array([[0., -r[2], r[1]], [r[2], 0., -r[0]], [-r[1], r[0], 0.]])
    relative = np.vstack((jacp - footp + skew @ footr, jacr - footr))
    root_dofs = np.arange(model.jnt_dofadr[model.joint('floating_base_joint').id],
                          model.jnt_dofadr[model.joint('floating_base_joint').id] + 6)
    np.testing.assert_allclose(relative[:, root_dofs], 0., atol=1e-12)
    dofs = model.jnt_dofadr[motion.jids[motion.ik_joints]]
    full = np.vstack((jacp, jacr))
    np.testing.assert_allclose(relative[:, dofs], full[:, dofs], atol=1e-12)
    motion._clearance_route = [np.zeros(2)]
    assert cartesian_waypoint_torque(motion, settings) is None
    motion._clearance_route = None
    motion.ik_method = 'solve_then_interpolate'
    assert cartesian_waypoint_torque(motion, settings) is None


def test_deployment_gates_and_applies_fresh_cartesian_torque():
    from types import SimpleNamespace as NS
    from real_grasp import Deployment

    deployment = Deployment.__new__(Deployment)
    deployment.cfg = {
        'cartesian_compensation': {'enabled': True, 'max_sample_age_sec': .1},
        'kd': np.zeros(2), 'motor_torque_limits': np.full(2, 10.),
    }
    deployment.cartesian_torque = np.array([3., -2.])
    deployment.cartesian_torque_sample_time = 10.
    deployment.operator = NS(grasp_enabled=True)
    deployment.stage = 'DESCEND'
    deployment.calibration_active = False
    deployment.state = {'q': np.zeros(2), 'dq': np.zeros(2)}
    deployment.q_command = np.zeros(2)
    kp, gravity = np.ones(2), np.zeros(2)
    np.testing.assert_allclose(
        deployment.cartesian_extra_torque(10.05, False, kp, gravity), [3., -2.])
    assert deployment.cartesian_extra_torque(10.2, False, kp, gravity) is None
    assert deployment.cartesian_extra_torque(10.05, True, kp, gravity) is None
    deployment.operator.grasp_enabled = False
    assert deployment.cartesian_extra_torque(10.05, False, kp, gravity) is None
    deployment.operator.grasp_enabled = True
    deployment.stage = 'STAND'
    assert deployment.cartesian_extra_torque(10.05, False, kp, gravity) is None
    deployment.stage = 'DESCEND'
    deployment.cfg['cartesian_compensation']['enabled'] = False
    assert deployment.cartesian_extra_torque(10.05, False, kp, gravity) is None

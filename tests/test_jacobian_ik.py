"""Termination checks for the Jacobian-only endpoint solver."""

import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from h1_2_wbc.kinematics.ik import ArmIK


class JacobianIKTests(unittest.TestCase):
    def test_step_cap_is_fixed_across_iterations_and_goal_changes(self):
        ik = object.__new__(ArmIK)
        ik.qadr = ik.dofs = ik.joint_ids = np.array([0])
        ik.model = SimpleNamespace(nv=1, jnt_range=np.array([[-100., 100.]]),
                                   site=lambda _: SimpleNamespace(id=0))
        ik.data = SimpleNamespace(qpos=np.zeros(1))
        ik.settings = SimpleNamespace(orientation_weight=1., joint_margin=.005,
                                      transpose_gain=30., max_step=.2, solve_backtracks=12)
        ik._pose_error = lambda data, target, *args: (
            np.array([target[0] - data.qpos[0], 0., 0.]), np.zeros(3))

        def jacobian(model, data, jp, jr, sid):
            jp[0, 0] = 1.

        q = np.zeros(1)
        caps = []
        with patch('h1_2_wbc.kinematics.ik.mujoco.mj_forward'), patch(
            'h1_2_wbc.kinematics.ik.mujoco.mj_jacSite', side_effect=jacobian,
        ):
            for _ in range(10):
                result = ik.step(q, np.array([50., 0., 0.]), np.eye(3), 'grasp_site', True)
                caps.append(ik.last_step_limit)
                self.assertLessEqual(float(np.max(np.abs(result - q))), .2 + 1e-12)
                self.assertLess(ik.last_step_error[1], ik.last_step_error[0])
                q = result
            ik.step(q, np.array([51., 0., 0.]), np.eye(3), 'grasp_site', True)
        np.testing.assert_allclose(caps, np.full(10, .2))
        self.assertAlmostEqual(ik.last_step_limit, .2)

    def test_nonlinear_pose_error_decreases_and_joint_limits_are_respected(self):
        ik = object.__new__(ArmIK)
        ik.qadr = ik.dofs = ik.joint_ids = np.array([0])
        ik.model = SimpleNamespace(nv=1, jnt_range=np.array([[0., 2.]]),
                                   site=lambda _: SimpleNamespace(id=0))
        ik.data = SimpleNamespace(qpos=np.array([.1]))
        ik.settings = SimpleNamespace(orientation_weight=1., joint_margin=.005,
                                      transpose_gain=100., max_step=10., solve_backtracks=12)
        ik.tracking_damping = None
        ik._pose_error = lambda data, *args: (
            np.array([1. - data.qpos[0]**2, 0., 0.]), np.zeros(3))

        def jacobian(model, data, jp, jr, sid):
            jp[0, 0] = 2. * data.qpos[0]

        q = np.array([.1])
        costs = []
        with patch('h1_2_wbc.kinematics.ik.mujoco.mj_forward'), patch(
            'h1_2_wbc.kinematics.ik.mujoco.mj_jacSite', side_effect=jacobian,
        ):
            for _ in range(12):
                costs.append((1. - q[0]**2)**2)
                q = ik.step(q, np.zeros(3), np.eye(3), 'grasp_site', True)
                self.assertTrue(.005 <= q[0] <= 1.995)
            costs.append((1. - q[0]**2)**2)
        self.assertTrue((np.diff(costs) <= 1e-14).all())
        self.assertLess(costs[-1], costs[0] * 1e-6)

    def test_observation_posture_control_only_changes_nullspace_joint(self):
        ik = object.__new__(ArmIK)
        ik.qadr = ik.dofs = np.arange(7)
        ik.model = SimpleNamespace(
            nv=7, jnt_range=np.tile([-2., 2.], (7, 1)),
            site=lambda _: SimpleNamespace(id=0),
        )
        ik.joint_ids = np.arange(7)
        ik.data = SimpleNamespace(qpos=np.zeros(7))
        ik.settings = SimpleNamespace(
            orientation_weight=1., joint_margin=.005, transpose_gain=30.,
            singular_tolerance=1e-5, elbow_clearance=.03, elbow_clearance_weight=2.,
            elbow_outward_target=.1, elbow_outward_weight=.8,
            min_elbow_clearance=.01, min_elbow_outward_offset=.018,
            max_step=1., clearance_backtracks=8,
        )
        ik.tracking_damping = None
        ik.elbow_clearance_enabled = ik.elbow_outward_enabled = False
        ik.posture_reference_weight = .25
        ik._pose_error = lambda *args: (np.zeros(3), np.zeros(3))
        ik.elbow_clearance = Mock(side_effect=AssertionError('clearance constraint is disabled'))
        ik.elbow_outward_offset = Mock(side_effect=AssertionError('outward constraint is disabled'))

        def jacobian(model, data, jp, jr, sid):
            jp[:, :3] = np.eye(3)
            jr[:, 3:6] = np.eye(3)

        with patch('h1_2_wbc.kinematics.ik.mujoco.mj_forward'), patch(
            'h1_2_wbc.kinematics.ik.mujoco.mj_jacSite', side_effect=jacobian,
        ):
            result = ik.step(np.zeros(7), np.zeros(3), np.eye(3), 'grasp_site', True,
                             posture_reference=np.ones(7))
        # The first six joints span the Cartesian task; joint seven is redundant.
        np.testing.assert_allclose(result, [0., 0., 0., 0., 0., 0., .25], atol=1e-12)

    def make_solver(self, iterations=10):
        ik = object.__new__(ArmIK)
        ik.model = None
        ik.elbow_clearance_enabled = True
        ik.data = SimpleNamespace(qpos=np.zeros(1))
        ik.qadr = np.array([0])
        ik.settings = SimpleNamespace(
            solve_max_iterations=iterations, solve_stall_tolerance=1e-8,
            solve_endpoint_position_tolerance=.01,
            solve_endpoint_orientation_tolerance=.01,
            solve_step_orientation_weight=.1,
        )
        ik._pose_error = lambda data, position, *args: (position - data.qpos, np.zeros(3))
        ik.step = Mock(side_effect=lambda q, *args, **kwargs: q + .1)
        ik._validate_interpolation_path = Mock()
        return ik

    @patch('h1_2_wbc.kinematics.ik.mujoco.mj_forward')
    def test_returns_immediately_when_target_already_reached(self, _forward):
        ik = self.make_solver()
        result = ik.solve(np.zeros(1), np.zeros(1), np.eye(3), 'grasp_site', True)
        ik.step.assert_not_called()
        np.testing.assert_allclose(result, [0.])
        ik._validate_interpolation_path.assert_called_once()

    @patch('h1_2_wbc.kinematics.ik.mujoco.mj_forward')
    def test_stops_after_reaching_tolerance(self, _forward):
        ik = self.make_solver()
        result = ik.solve(np.zeros(1), np.array([.3]), np.eye(3), 'grasp_site', True)
        self.assertEqual(ik.step.call_count, 3)
        np.testing.assert_allclose(result, [.3])

    @patch('h1_2_wbc.kinematics.ik.mujoco.mj_forward')
    def test_unreachable_target_has_bounded_iterations(self, _forward):
        ik = self.make_solver(iterations=3)
        result = ik.solve(np.zeros(1), np.array([100.]), np.eye(3), 'grasp_site', True)
        self.assertEqual(ik.step.call_count, 3)
        np.testing.assert_allclose(result, [.3])
        ik._validate_interpolation_path.assert_called_once()

    @patch('h1_2_wbc.kinematics.ik.mujoco.mj_forward')
    def test_disabling_outward_allows_inward_path_but_retains_clearance(self, _forward):
        ik = self.make_solver()
        ik.settings.interpolation_max_step = .1
        ik.settings.min_elbow_clearance = .01
        ik.settings.min_elbow_outward_offset = .018
        ik.elbow_clearance = lambda data: .02
        ik.elbow_outward_offset = lambda data: .1 - data.qpos[0]
        validate = lambda: ArmIK._validate_interpolation_path(ik, np.zeros(1), np.array([.3]))
        ik.elbow_outward_enabled = True
        with self.assertRaises(RuntimeError):
            validate()
        ik.elbow_outward_enabled = False
        validate()
        ik.elbow_clearance = lambda data: .02 if data.qpos[0] == 0 else -.01
        with self.assertRaises(RuntimeError):
            validate()


if __name__ == '__main__':
    unittest.main()

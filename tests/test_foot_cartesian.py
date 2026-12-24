import unittest
from types import SimpleNamespace as NS

import numpy as np

from h1_2_wbc.planning.foot_cartesian import track_foot_cartesian
from h1_2_wbc.kinematics.upper_body_ik import UpperBodyIK
from h1_2_wbc.tasks.grasp.execution import GraspExecutionMixin


class FootCartesianTests(unittest.TestCase):
    def test_waist_ik_bound_is_60_degrees_with_model_limit_retained(self):
        from h1_2_wbc.models import robot_spec
        model = robot_spec().compile()
        solver = UpperBodyIK(model, allow_waist=True)
        waist = model.joint('torso_joint').id
        self.assertAlmostEqual(solver.low[0], max(model.jnt_range[waist, 0], -np.deg2rad(60)))
        self.assertAlmostEqual(solver.high[0], min(model.jnt_range[waist, 1], np.deg2rad(60)))

    def make_motion(self):
        class IK:
            hand_body = 0
            last_solve_converged = True
            def __init__(self):
                self.seeds = []
                self.references = []
            def solve_cartesian(self, seed, position, rotation, site_name, orientation_site, *, posture_reference, max_iterations, accept_unconverged, max_step_rad, max_gain):
                if max_iterations != 20:
                    raise AssertionError('Unexpected waypoint IK iteration budget')
                if not accept_unconverged:
                    raise AssertionError('Waypoint should accept unconverged bounded solutions')
                if max_step_rad != .02:
                    raise AssertionError('Unexpected IK iteration step limit')
                if max_gain != 3.:
                    raise AssertionError('Unexpected IK gain limit')
                self.seeds.append(seed.copy())
                self.references.append(posture_reference.copy())
                return np.array([position[0]])
        site = NS(xpos=np.zeros(3), xmat=np.eye(3).ravel())
        return NS(data=NS(qpos=np.array([0.]), site=lambda _: site), ik=IK(),
                  target=np.array([0.]), ik_joints=np.array([0]), names=['waist'],
                  settings=NS(ik=NS(cartesian_linear_speed=1., cartesian_angular_speed=1.,
                                    interpolation_max_step=.1)), _cartesian_hz=10.,
                  _cartesian_segment=None, commanded_robot_positions={'waist': 0.})

    def test_does_not_wait_for_sender_and_uses_fresh_measured_seed(self):
        m = self.make_motion()
        goal = np.array([.3, 0., 0.])
        def tick():
            track_foot_cartesian(m, goal, np.eye(3), 'site', True)
        tick()
        self.assertAlmostEqual(m.target[0], .05)
        first_phase = m._cartesian_phase
        m.data.qpos[0] = .04
        tick()
        self.assertEqual(len(m.ik.seeds), 2)
        self.assertAlmostEqual(m.ik.seeds[-1][0], .04)
        self.assertAlmostEqual(m.ik.references[-1][0], .05)
        self.assertAlmostEqual(m.target[0], .10)
        self.assertGreater(m._cartesian_phase, first_phase)

    def test_clips_joint_step_without_resolving_waypoint(self):
        m = self.make_motion()
        track_foot_cartesian(m, np.array([.3, 0., 0.]), np.eye(3), 'site', True)
        self.assertGreater(m.target[0], 0.)
        self.assertAlmostEqual(m.target[0], .05)
        self.assertEqual(len(m.ik.seeds), 1)
        self.assertAlmostEqual(m._cartesian_phase, 1. / 3.)

    def test_pregrasp_diagnostic_captures_raw_ik_before_output_limit(self):
        m = self.make_motion()
        site = NS(xpos=np.array([.1, 0., 0.]), xmat=np.eye(3).ravel())
        m.ik.data = NS(site=lambda name: site)
        m.arm_ik_stage = 'approach'
        track_foot_cartesian(m, np.array([.3, 0., 0.]), np.eye(3), 'grasp_site', True)
        self.assertAlmostEqual(m.target[0], .05)
        self.assertAlmostEqual(m.pregrasp_ik_diagnostic['position'][0], .1)
        self.assertIs(m.pregrasp_ik_diagnostic['segment'], m._cartesian_segment)
        site.xpos[0] = 9.
        self.assertAlmostEqual(m.pregrasp_ik_diagnostic['position'][0], .1)

    def test_final_waypoint_clipping_catches_up_on_later_solves(self):
        m = self.make_motion()
        goal = np.array([.1, 0., 0.])
        track_foot_cartesian(m, goal, np.eye(3), 'site', True)
        self.assertEqual(m._cartesian_phase, 1.)
        self.assertFalse(m._foot_cartesian_final_target_ready)
        for _ in range(1):
            track_foot_cartesian(m, goal, np.eye(3), 'site', True)
        self.assertTrue(m._foot_cartesian_final_target_ready)
        self.assertAlmostEqual(m.target[0], .1)
        self.assertEqual(len(m.ik.seeds), 2)

    def test_unconverged_result_is_sent_with_step_limit(self):
        m = self.make_motion()
        m.ik.last_solve_converged = False
        track_foot_cartesian(m, np.array([.3, 0., 0.]), np.eye(3), 'site', True)
        self.assertAlmostEqual(m.target[0], .05)
        self.assertEqual(len(m.ik.seeds), 1)

    def test_endpoint_reference_does_not_block_completion_and_keeps_solving(self):
        m = self.make_motion()
        m.task_settings = NS(joint_tolerance_deg=5.)
        m.arm_posture_reference = np.array([.5])
        goal = np.array([.1, 0., 0.])
        track_foot_cartesian(m, goal, np.eye(3), 'site', True)
        self.assertAlmostEqual(m.ik.references[0][0], .5)
        self.assertEqual(m._cartesian_phase, 1.)
        m.data.qpos[0] = .07
        track_foot_cartesian(m, goal, np.eye(3), 'site', True)
        self.assertEqual(len(m.ik.seeds), 2)
        self.assertAlmostEqual(m.ik.seeds[-1][0], .07)

    def test_final_waypoint_keeps_solving_during_four_second_hold(self):
        m = self.make_motion()
        goal = np.array([.1, 0., 0.])
        for i in range(201):
            m.data.qpos[0] = i * .0001
            track_foot_cartesian(m, goal, np.eye(3), 'site', True)
        self.assertEqual(len(m.ik.seeds), 201)
        self.assertAlmostEqual(m.ik.seeds[-1][0], .02)
        self.assertEqual(m._cartesian_phase, 1.)

    def test_nullspace_projects_posture_correction_away_from_primary_task(self):
        solver = UpperBodyIK.__new__(UpperBodyIK)
        solver.low, solver.high = np.array([-1., -1.]), np.array([1., 1.])
        jacobian = np.array([[1., 0.]])
        step = solver._nullspace_step(jacobian, np.zeros(2), np.ones(2))
        np.testing.assert_allclose(jacobian @ step, 0., atol=1e-12)
        self.assertGreater(step[1], 0.)

    def test_grasp_dwell_starts_at_final_waypoint_before_close(self):
        task = GraspExecutionMixin()
        task.stage = 'DESCEND'
        task.cfg = NS(descent_close_position_tolerance=.01, descent_close_timeout=4.,
                      get=lambda key, default: 2. if key == 'pregrasp_dwell_seconds' else default)
        task.motion = NS(ik_method='foot_cartesian', arm_goal=object(), _cartesian_segment=object(),
                         _cartesian_phase=.9, _foot_cartesian_final_target_ready=False,
                         data=NS(site=lambda _: NS(xpos=np.zeros(3))))
        task.grasp = np.zeros(3)
        task.saved_pose = None
        task.state = NS(time=10.)
        task.grasp_dwell_started = None
        task.transition = lambda stage: setattr(task, 'stage', stage)
        task._tick_approach(10.)
        self.assertIsNone(task.grasp_dwell_started)
        task.motion._cartesian_phase = 1.
        task.motion._foot_cartesian_final_target_ready = True
        task._tick_approach(10.)
        self.assertEqual(task.grasp_dwell_started, 10.)
        task.state.time = 11.99
        task._tick_approach(11.99)
        self.assertEqual(task.stage, 'DESCEND')
        task.state.time = 12.
        task._tick_approach(12.)
        self.assertEqual(task.stage, 'CLOSE')


if __name__ == '__main__':
    unittest.main()

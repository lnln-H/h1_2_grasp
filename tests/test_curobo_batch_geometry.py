"""CPU-only tests for batch target frame conversion; no CUDA initialized."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from h1_2_wbc.kinematics.curobo_ik import CuroboGraspIK, CuroboWorker, IK_NUM_SEEDS, mixed_joint_seeds, tool_goals_in_torso


class BatchGeometryTests(unittest.TestCase):
    def test_multi_target_current_state_can_be_flattened_by_curobo(self):
        import torch
        from scipy.stats import qmc

        solver = object.__new__(CuroboGraspIK)
        solver.torch = torch
        solver.names = ['j0', 'j1']
        solver.lower, solver.upper = np.full(2, -1.), np.full(2, 1.)
        solver.solver_order = [1, 0]
        solver.seed_sampler = qmc.Halton(d=2, scramble=True, seed=0)
        solver.data = SimpleNamespace(qpos=np.zeros(2))
        solver.arm_ik = SimpleNamespace(model=None, qadr=np.array([0, 1]))
        solver.Pose = lambda **kwargs: SimpleNamespace(**kwargs)
        solver.GoalToolPose = SimpleNamespace(from_poses=lambda *args, **kwargs: None)
        solver.JointState = SimpleNamespace(from_position=lambda p, **kwargs: SimpleNamespace(position=p))

        def solve_pose(goal, *, current_state, seed_config, return_seeds):
            # Reproduce cuRobo's flattening that failed with seed[:, 0].
            self.assertTrue(current_state.position.is_contiguous())
            flat = current_state.position.view(-1)
            torch.testing.assert_close(flat, torch.tensor([.2, .1] * 4))
            self.assertEqual(tuple(seed_config.shape), (4, 1024, 2))
            return SimpleNamespace(
                success=torch.ones((4, return_seeds), dtype=torch.bool),
                js_solution=SimpleNamespace(
                    position=seed_config[:, :return_seeds], joint_names=['j1', 'j0'],
                ),
            )

        solver.solver = SimpleNamespace(
            device_cfg=SimpleNamespace(device='cpu'), joint_names=['j1', 'j0'], solve_pose=solve_pose,
        )
        module = 'h1_2_wbc.kinematics.curobo_ik'
        with patch(module + '.mujoco.mj_kinematics'), patch(
            module + '.tool_goals_in_torso', return_value=(np.zeros((4, 3)), np.tile([1., 0., 0., 0.], (4, 1))),
        ):
            rows = solver.solve(np.array([.1, .2]), np.zeros((4, 3)), np.eye(3))
        for row in rows:
            np.testing.assert_allclose(row, [[.1, .2]])

    def test_worker_reports_original_error(self):
        import io
        worker = object.__new__(CuroboWorker)
        worker.python = 'worker-python'
        worker.process = SimpleNamespace(
            stdin=io.StringIO(), stdout=io.StringIO('{"error": "original CUDA failure"}\n'),
        )
        with self.assertRaisesRegex(RuntimeError, 'original CUDA failure'):
            worker._exchange({})

    def test_mixed_seeds_preserve_current_limits_and_local_global_counts(self):
        # Nonuniform limits in solver order, with the current pose at limits:
        # the local interval must be intersected rather than clipped afterward.
        lower = np.array([-2., -.4, -1.])
        upper = np.array([1., .6, 2.])
        current = np.array([-2., .6, -1.])
        samples = np.full((2, IK_NUM_SEEDS - 1, 3), .5)
        samples[1] = .75
        seeds = mixed_joint_seeds(current, lower, upper, samples)
        self.assertEqual(seeds.shape, (2, 1024, 3))
        np.testing.assert_array_equal(seeds[:, 0], np.tile(current, (2, 1)))
        self.assertTrue((seeds >= lower).all() and (seeds <= upper).all())
        radius = .1 * (upper - lower)
        local = (np.abs(seeds - current) <= radius + 1e-12).all(axis=-1)
        np.testing.assert_array_equal(local.sum(axis=1), [102, 102])
        # Different per-target unit samples must produce different seed rows.
        self.assertFalse(np.array_equal(seeds[0, 1:], seeds[1, 1:]))

    def test_four_targets_keep_distinct_orientations(self):
        identity = np.eye(3)
        torso = SimpleNamespace(xmat=identity.ravel(), xpos=np.array([1., 2., 3.]))
        hand = SimpleNamespace(xmat=identity.ravel(), xpos=np.zeros(3))
        site = SimpleNamespace(xmat=identity.ravel(), xpos=np.array([0., 0., .1]))
        data = SimpleNamespace(body=lambda name: torso if name == 'torso_link' else hand,
                               site=lambda name: site)
        positions = np.array([[1., 2., 4.], [1.1, 2., 4.], [1.2, 2., 4.], [1.3, 2., 4.]])
        rotations = Rotation.from_euler('y', [[0.], [30.], [60.], [90.]], degrees=True).as_matrix()
        local, wxyz = tool_goals_in_torso(data, positions, rotations)
        expected = positions - torso.xpos - np.einsum('nij,j->ni', rotations, site.xpos)
        np.testing.assert_allclose(local, expected, atol=1e-12)
        reconstructed = Rotation.from_quat(wxyz[:, [1, 2, 3, 0]]).as_matrix()
        np.testing.assert_allclose(reconstructed, rotations, atol=1e-12)

    def test_single_rotation_broadcast_and_invalid_shape(self):
        value = SimpleNamespace(xmat=np.eye(3).ravel(), xpos=np.zeros(3))
        data = SimpleNamespace(body=lambda name: value, site=lambda name: value)
        _, quats = tool_goals_in_torso(data, np.zeros((4, 3)), np.eye(3))
        np.testing.assert_allclose(quats, np.tile([1., 0., 0., 0.], (4, 1)))
        with self.assertRaises(ValueError):
            tool_goals_in_torso(data, np.zeros((4, 3)), np.zeros((2, 3, 3)))


if __name__ == '__main__':
    unittest.main()

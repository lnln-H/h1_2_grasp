import tempfile
import unittest
from types import SimpleNamespace

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from h1_2_wbc.configuration import load_config
from h1_2_wbc.model_builders.scene import build_scene
from h1_2_wbc.planning.grasp.selection import grasp_rank_key, mirrored_left_hand_rotation, world_z_rotation_difference


class MirroredGraspRankingTests(unittest.TestCase):
    def test_smallest_angle_wins_over_camera_convergence_and_score(self):
        small = [0.] * 28
        big = [0.] * 28
        small[27], big[27] = .2, .4
        small[5], big[5] = 1.4, .1
        small[21], big[21] = False, True
        small[24], big[24] = .2, 0.
        small[3], big[3] = 20., 0.
        small[26], big[26] = -1., 1.
        self.assertIs(min([big, small], key=grasp_rank_key), small)

    def test_world_yaw_uses_shortest_wrap_and_ignores_roll(self):
        ref = Rotation.from_euler('xyz', [0., 0., 179.], degrees=True).as_matrix()
        target = Rotation.from_euler('xyz', [80., 25., -179.], degrees=True).as_matrix()
        self.assertAlmostEqual(np.degrees(world_z_rotation_difference(ref, target)), 2.)
        vertical = Rotation.from_euler('y', 90., degrees=True).as_matrix()
        self.assertTrue(np.isinf(world_z_rotation_difference(ref, vertical)))

    def test_mirror_uses_left_joints_without_changing_state(self):
        cfg = load_config(config_name='paperbox_upper_body_foundationpose')
        with tempfile.TemporaryDirectory() as folder:
            path, _ = build_scene(cfg, folder)
            model = mujoco.MjModel.from_xml_path(str(path))
            data = mujoco.MjData(model)
            names = ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw')
            values = (.3, .25, -.2, .4, .3, -.1, .15)
            signs = (1, -1, -1, 1, -1, 1, -1)
            for name, val in zip(names, values):
                data.joint(f'left_{name}_joint').qpos[0] = val
            data.joint('torso_joint').qpos[0] = .2
            mujoco.mj_forward(model, data)
            before = data.qpos.copy()
            observed = mirrored_left_hand_rotation(SimpleNamespace(model=model, data=data))
            np.testing.assert_array_equal(before, data.qpos)
            for name, val, sign in zip(names, values, signs):
                data.joint(f'right_{name}_joint').qpos[0] = sign * val
            mujoco.mj_forward(model, data)
            expected = data.site('grasp_site').xmat.reshape(3, 3)
            self.assertLess(Rotation.from_matrix(observed @ expected.T).magnitude(), 1e-10)
            self.assertAlmostEqual(np.linalg.det(observed), 1.)

class RotationOnlySelectionTests(unittest.TestCase):
    def test_selects_full_rotation_without_ik_and_prepares_motion(self):
        from h1_2_wbc.simulation.tasks.grasp.task import GraspTask
        cfg = load_config(config_name='paperbox_upper_body_foundationpose', overrides=[
            'controller.ik.method=foot_cartesian', 'task.grasp_selection_mode=rotation_only',
            'task.execute_unconverged_ik=false'])
        with tempfile.TemporaryDirectory() as folder:
            path, metadata = build_scene(cfg, folder)
            model = mujoco.MjModel.from_xml_path(str(path))
            task = GraspTask(model, metadata, cfg)
            try:
                motion = task.motion
                motion.data.qpos[:] = model.qpos0
                for name, value in cfg.controller.initial_arm.items():
                    motion.data.joint(name).qpos[0] = value
                mujoco.mj_forward(model, motion.data)
                motion.hold_current()
                task.saved_pose_candidates = task._load_pose_candidates()
                task.grasp_candidate_diagnostics = []
                task.vision_localization = True
                state = SimpleNamespace(object_position=np.array([.075, -.2, .8025]),
                                        object_quaternion=np.array([1., 0., 0., 0.]), time=0.)
                task._select_saved_pose(state, verbose=False)
                self.assertEqual(motion.ik.solve_calls, 0)
                self.assertIsNone(task.saved_arm_plan)
                self.assertIsNone(task.pose_ik_reachable)
                self.assertTrue(task.grasp_candidate_diagnostics)
                self.assertTrue(all(not d['ik_checked'] for d in task.grasp_candidate_diagnostics))
                best = min(d['rotation_deg'] for d in task.grasp_candidate_diagnostics)
                self.assertAlmostEqual(task.pose_rotation_error_deg, best)
                # An observation reference remains authoritative even if the
                # current hand orientation changes during preparation.
                pose = task.saved_pose_candidates[0][1]
                offset = task.saved_pose_candidates[0][3]
                candidates = list(task._candidate_grasps(state, pose, offset))
                task.observation_reference_rotation = candidates[-1][3].copy()
                task._select_saved_pose(state, verbose=False)
                self.assertAlmostEqual(task.pose_rotation_error_deg, 0., places=6)
                np.testing.assert_allclose(task.grasp_rotation, candidates[-1][3], atol=1e-8)
                self.assertEqual(len(task.approach_fingers), len(motion.hand))
                task.planning_object_position = state.object_position
                task.planning_object_quaternion = state.object_quaternion
                task._configure_saved_geometry()
                self.assertTrue(np.isfinite(task.above_object).all())
                task._move_saved(task.above_object, pregrasp_motion=True)
                self.assertIsNone(motion.arm_posture_reference)
                motion.action()
                self.assertEqual(motion.ik.solve_calls, 1)
            finally:
                task.close()

def test_pregrasp_tracking_logs_actual_minus_target_and_throttles(capsys, monkeypatch, tmp_path):
    monkeypatch.setenv("HOME", str(tmp_path))
    log = tmp_path / ".ros/log/pregrasp.log"
    from h1_2_wbc.tasks.grasp.execution import GraspExecutionMixin
    site = SimpleNamespace(xpos=np.array([1.1, 2., 3.]),
                           xmat=Rotation.from_euler('z', 90, degrees=True).as_matrix().ravel())
    motion = SimpleNamespace(data=SimpleNamespace(site=lambda name: site, qpos=np.zeros(1), qvel=np.zeros(1)),
                             ik_joints=np.array([0]), qadr=np.array([0]), jids=np.array([0]),
                             target=np.zeros(1), model=SimpleNamespace(jnt_dofadr=np.array([0])), names=['joint'])
    cfg = SimpleNamespace(position_tolerance=.01, orientation_tolerance_deg=5.,
                          joint_tolerance_deg=5., speed_tolerance_deg_s=20., motion_feedback_checks_enabled=False)
    task = SimpleNamespace(motion=motion, cfg=cfg, above_object=np.array([1., 2., 3.]),
                           pregrasp_rotation=np.eye(3), grasp_rotation=np.eye(3))
    GraspExecutionMixin._print_above_object_diagnostics(task, 0.)
    assert not capsys.readouterr().out
    output = log.read_text()
    assert 'position_error_xyz_m=[0.1 0.  0. ]' in output
    assert 'position_error_m=0.100000' in output
    assert 'rotation_error_deg=90.000' in output
    assert 'actual_quat=' in output and 'target_quat=' in output
    assert 'feedback_checks_disabled' in output
    segment = object()
    motion.ik_method = 'foot_cartesian'; motion._cartesian_segment = segment
    motion.pregrasp_ik_diagnostic = dict(position=np.array([1.2, 2., 3.]), rotation=np.eye(3),
        goal_position=task.above_object.copy(), goal_rotation=np.eye(3),
        segment=segment, phase=.5, converged=False)
    GraspExecutionMixin._print_above_object_diagnostics(task, 2.)
    assert not capsys.readouterr().out
    output = log.read_text()
    assert '[pregrasp IK solution] position_error_m=0.200000 rotation_error_deg=0.000' in output

    GraspExecutionMixin._print_above_object_diagnostics(task, 3.)
    assert capsys.readouterr().out == ''
    assert log.read_text() == output
    GraspExecutionMixin._print_above_object_diagnostics(task, 3., status="ready")
    summary = capsys.readouterr().out
    assert len(summary.splitlines()) == 1
    assert "IK 200.0 mm" in summary and "实测 100.0 mm" in summary
    assert "未启用到位检查" in summary
    assert "pregrasp joint tracking" in log.read_text()


if __name__ == '__main__':
    unittest.main()

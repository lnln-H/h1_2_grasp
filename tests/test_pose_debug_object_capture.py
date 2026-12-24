from pathlib import Path
import json
from types import SimpleNamespace as NS
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'realworld/grasp'))
from pose_debug import PoseDebugDeployment, teaching_foot_poses


def candidate(tmp_path):
    d = PoseDebugDeployment.__new__(PoseDebugDeployment)
    d.operator = NS(phase='POLICY', teach_held=False, stop_pending=False, received=100.0)
    d.exit_requested = False
    d.stage = 'STAND'
    d.debug_observing = d.vision_request_active = True
    d.teach_active = False
    d.lowcmd_ownership = lambda: None
    d.fresh_measurements = lambda now: None
    d.node = NS(get_clock=lambda: NS(now=lambda: NS(nanoseconds=100_000_000_000)))
    d.cfg = dict(vision_max_age_sec=1.5, sync_tolerance=0.05,
                 object_asset='paperbox', tuning_file=str(tmp_path / 'tuning.yaml'))
    d.vision = (np.eye(4), 99.9)
    d.vision_object = np.eye(4)
    d.vision_image_joints = np.zeros(27)
    d.history = [(99.9, np.zeros(27))]
    d.vision_fault = None
    d.taught_pair = {}
    d.q_command = np.zeros(27)
    d.auto_prompt = None
    d.log = lambda *args: None
    return d


def test_manual_capture_freezes_current_candidate(tmp_path, monkeypatch):
    monkeypatch.setattr('pose_debug.time.monotonic', lambda: 100.0)
    d = candidate(tmp_path)
    path = Path(d.save_object())
    assert path.is_file()
    saved = json.loads(path.read_text())
    assert saved['frame'] == 'right_ankle_roll_link'
    assert saved['pose']['position_m'] == [0., 0., 0.]
    assert d.recorded_object['image_stamp'] == 99.9
    assert not d.debug_observing and not d.vision_request_active


def test_capture_service_succeeds_when_prompt_cancel_invalidates_candidate(tmp_path, monkeypatch):
    monkeypatch.setattr('pose_debug.time.monotonic', lambda: 100.0)
    d = candidate(tmp_path)
    d.vision_object[:3, 3] = [0.1, 0.2, 0.3]
    messages = []
    d.log = lambda message, *args: messages.append(message)

    def cancel():
        d.vision = d.vision_object = None

    d.auto_prompt = NS(cancel=cancel)
    response = d.save_service('object', NS(success=False, message=''))

    assert response.success
    assert Path(response.message).is_file()
    assert d.vision_object is None
    np.testing.assert_allclose(d.recorded_object['pelvis_object'][:3, 3], [0.1, 0.2, 0.3])
    assert any('right_foot XYZ=[0.0, 0.0, 0.0]' in message for message in messages)
    assert not d.debug_observing and not d.vision_request_active


def test_teaching_uses_right_foot_for_wrist_and_relative_pose():
    from scipy.spatial.transform import Rotation
    pelvis_foot = np.eye(4)
    pelvis_foot[:3, :3] = Rotation.from_euler('z', 40, degrees=True).as_matrix()
    pelvis_foot[:3, 3] = [0.2, -0.1, -0.8]
    foot_object = np.eye(4); foot_object[:3, 3] = [0.6, 0.2, 0.4]
    expected_wrist = np.eye(4); expected_wrist[:3, 3] = [0.5, 0.1, 0.6]
    expected_hand = np.eye(4); expected_hand[:3, 3] = [0.55, 0.1, 0.6]
    wrist, hand, relative, relative_hand = teaching_foot_poses(
        pelvis_foot, foot_object, pelvis_foot @ expected_wrist, pelvis_foot @ expected_hand)
    np.testing.assert_allclose(wrist, expected_wrist, atol=1e-12)
    np.testing.assert_allclose(hand, expected_hand, atol=1e-12)
    np.testing.assert_allclose(foot_object @ relative, expected_wrist, atol=1e-12)
    np.testing.assert_allclose(foot_object @ relative_hand, expected_hand, atol=1e-12)


def test_delayed_capture_with_matching_joints(tmp_path, monkeypatch):
    monkeypatch.setattr('pose_debug.time.monotonic', lambda: 100.0)
    d = candidate(tmp_path)
    d.vision = (np.eye(4), 96.454)
    d.history = [(96.454, np.zeros(27))]
    d.save_object()
    assert d.recorded_object['image_stamp'] == 96.454


@pytest.mark.parametrize('failure', ['future', 'sync', 'invalid', 'missing'])
def test_manual_capture_rejects_bad_candidate(tmp_path, monkeypatch, failure):
    monkeypatch.setattr('pose_debug.time.monotonic', lambda: 100.0)
    d = candidate(tmp_path)
    if failure == 'future':
        d.vision = (np.eye(4), 101.)
        d.history = [(101., np.zeros(27))]
    if failure == 'sync': d.history = [(99.0, np.zeros(27))]
    if failure == 'invalid': d.vision_object[0, 0] = np.nan
    if failure == 'missing': d.vision = None
    with pytest.raises(ValueError):
        d.save_object()
    assert d.debug_observing
    assert not (tmp_path / 'taught/observed_object_right.json').exists()


def test_save_observation_preserves_overlay_and_updates_running_pose(tmp_path, monkeypatch):
    import pose_debug
    monkeypatch.setattr(pose_debug.time, 'monotonic', lambda: 100.0)
    d = candidate(tmp_path)
    d.debug_observing = False
    d.fresh_measurements = lambda now: (np.zeros(27), np.zeros(12))
    d.kin = NS(model=NS(joint=lambda name: NS(range=(-1., 1.))))
    path = tmp_path / 'tuning_taught_right.yaml'
    path.write_text('capture_object_asset: paperbox\ntask:\n  grasp_pose: retained.json\n')
    d.save_observation()
    overlay = yaml.safe_load(path.read_text())
    assert overlay['task']['grasp_pose'] == 'retained.json'
    assert len(overlay['task']['vision_observation_arm']) == 7
    assert overlay['task']['vision_observation_arm'] == d.observation_arm


def test_save_observation_rejects_out_of_limit(tmp_path, monkeypatch):
    monkeypatch.setattr('pose_debug.time.monotonic', lambda: 100.0)
    d = candidate(tmp_path)
    d.debug_observing = False
    d.fresh_measurements = lambda now: (np.full(27, 2.), np.zeros(12))
    d.kin = NS(model=NS(joint=lambda name: NS(range=(-1., 1.))))
    with pytest.raises(ValueError, match='Invalid observation'):
        d.save_observation()
    assert not (tmp_path / 'tuning_taught_right.yaml').exists()


def test_both_sides_save_and_reload_without_touching_legacy_pair(tmp_path, monkeypatch):
    from shutil import copytree
    from grasp_core import Kinematics, load_settings
    from h1_2_wbc.configuration import load_real_grasp_config
    from task_adapter import RealTaskAdapter, MeasuredSnapshot
    root = Path(__file__).resolve().parents[1]
    copytree(root / 'realworld/grasp/tasks/silver_block', tmp_path, dirs_exist_ok=True)
    old = {p: p.read_bytes() for p in tmp_path.rglob('*') if p.is_file()}
    monkeypatch.setattr('pose_debug.time.monotonic', lambda: 100.)
    monkeypatch.delenv('H1_OBSERVATION_CAMERA', raising=False)
    monkeypatch.setenv('H1_BRIDGE_PARAMS', str(root / 'realworld/deployment/config/H1_2_bridge_hardware.yaml'))
    cfg = load_settings(tmp_path / 'task.yaml', root)
    for side in ('left', 'right'):
        d = candidate(tmp_path)
        d.cfg = dict(cfg, grasp_side=side)
        d.kin = Kinematics(d.cfg)
        d.profile = load_real_grasp_config(cfg['grasp_program'], cfg['object_asset'], cfg['tuning_file'], side=side)
        d.debug_observing = False
        d.debug_hand_target = np.array([1., 1., 1., 1., 1., 0.] * 2)
        q = cfg['default_q'].copy()
        d.fresh_measurements = lambda now: (q.copy(), d.debug_hand_target.copy())
        d.recorded_object = dict(foot_object=np.eye(4), image_stamp=99.9)
        d.save_observation()
        d.save_pose('pregrasp')
        assert 'grasp_pose' not in yaml.safe_load(d.overlay_path.read_text())['task']
        q[d.teach_arm.start] += .15
        d.save_pose('grasp')
        pair = json.loads(next((tmp_path / 'taught').glob(f'pair_{side}_*.json')).read_text())
        assert pair['hand_frame'] == side + '_base_link'
        assert all(k.startswith(side + '_') for k in pair['finger_targets']['closed'])
        snapshot = MeasuredSnapshot(0., 0., q, np.zeros(27), d.debug_hand_target, np.array([0., 0., 1.]))
        adapter = RealTaskAdapter(d.cfg, snapshot)
        try:
            pose = adapter.task.saved_pose_candidates[0][1]
            np.testing.assert_allclose(pose.wrist_position_in_object, pair['wrist_in_object']['position_m'])
            np.testing.assert_allclose(pose.pregrasp_position_in_object, pair['pregrasp_in_object']['position_m'])
            assert set(adapter.config.task.vision_observation_arm) == set(d.observation_arm)
            finish = adapter.config.task.finish_return_arm
            assert set(finish) == set(d.observation_arm) | {'torso_joint'}
            original = yaml.safe_load((tmp_path / 'tuning.yaml').read_text())['task']['finish_return_arm']
            for name, value in original.items():
                target = name.replace('right_', 'left_', 1) if side == 'left' else name
                expected = -value if side == 'left' and name.endswith(('_roll_joint', '_yaw_joint')) else value
                assert finish[target] == pytest.approx(expected)
            assert finish['torso_joint'] == pytest.approx(cfg['default_q'][12])
        finally:
            adapter.close()
    assert all(p.read_bytes() == data for p, data in old.items())
    assert not any(p.is_dir() for p in (tmp_path / 'taught').iterdir())

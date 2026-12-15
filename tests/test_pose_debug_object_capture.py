from pathlib import Path
from types import SimpleNamespace as NS
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'realworld/grasp'))
from pose_debug import PoseDebugDeployment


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
    assert any('pelvis XYZ=[0.1, 0.2, 0.3]' in message for message in messages)
    assert not d.debug_observing and not d.vision_request_active


@pytest.mark.parametrize('failure', ['stale', 'sync', 'invalid', 'missing'])
def test_manual_capture_rejects_bad_candidate(tmp_path, monkeypatch, failure):
    monkeypatch.setattr('pose_debug.time.monotonic', lambda: 100.0)
    d = candidate(tmp_path)
    if failure == 'stale': d.vision = (np.eye(4), 95.0)
    if failure == 'sync': d.history = [(99.0, np.zeros(27))]
    if failure == 'invalid': d.vision_object[0, 0] = np.nan
    if failure == 'missing': d.vision = None
    with pytest.raises(ValueError):
        d.save_object()
    assert d.debug_observing
    assert not (tmp_path / 'taught/observed_object.json').exists()


def test_save_observation_preserves_overlay_and_updates_running_pose(tmp_path, monkeypatch):
    import pose_debug
    monkeypatch.setattr(pose_debug.time, 'monotonic', lambda: 100.0)
    d = candidate(tmp_path)
    d.debug_observing = False
    d.fresh_measurements = lambda now: (np.zeros(27), np.zeros(12))
    d.kin = NS(model=NS(joint=lambda name: NS(range=(-1., 1.))))
    path = tmp_path / 'tuning_taught.yaml'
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
    assert not (tmp_path / 'tuning_taught.yaml').exists()

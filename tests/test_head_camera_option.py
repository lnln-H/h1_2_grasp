"""Head observation selection and prompt source checks; no ROS or hardware."""
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'realworld/grasp'))
from grasp_core import load_settings
from test_manual_task_prompt import load_prompt, Node


def test_head_default_and_override_extrinsic(monkeypatch, tmp_path):
    monkeypatch.setenv('H1_OBSERVATION_CAMERA', 'head')
    monkeypatch.delenv('H1_HEAD_CAMERA_CALIBRATION', raising=False)
    task = ROOT / 'realworld/grasp/tasks/paperbox/task.yaml'
    cfg = load_settings(task, ROOT)
    eye = cfg['hand_eye']
    actual = Rotation.from_quat(np.asarray(eye['quaternion_wxyz'])[[1, 2, 3, 0]]).as_matrix()
    mount = Rotation.from_euler('y', 0.8859291283123216)
    color = Rotation.from_quat([0.0006597930332645771, -0.00026204861933365464,
                                0.004543691873550415, 0.99998939037323])
    offset = [-0.00020862884412053972, 0.01491854153573513, 0.000011042822734452784]
    np.testing.assert_allclose(eye['translation'], np.array([0.11109, 0.01750, 0.68789]) + mount.apply(offset))
    expected = (mount * color * Rotation.from_quat([-.5, .5, -.5, .5])).as_matrix()
    np.testing.assert_allclose(actual, expected, atol=1e-12)
    path = tmp_path / 'head.yaml'
    path.write_text('reference_body: torso_link\ncamera_frame: head_color_optical_frame\ntranslation: [0.1, 0.2, 0.3]\nquaternion_wxyz: [1, 0, 0, 0]\n')
    monkeypatch.setenv('H1_HEAD_CAMERA_CALIBRATION', str(path))
    cfg = load_settings(task, ROOT)
    assert cfg['hand_eye']['reference_body'] == 'torso_link'
    assert cfg['auto_prompt_image_topic'] == '/camera/head/color/image_raw'
    assert cfg['auto_prompt_depth_topic'] == '/camera/head/aligned_depth_to_color/image_raw'
    path.write_text('reference_body: right_base_link\ncamera_frame: head_color_optical_frame\n')
    with pytest.raises(ValueError, match='Head calibration'):
        load_settings(task, ROOT)


def test_head_rejects_box_from_other_camera(monkeypatch):
    module = load_prompt(monkeypatch)
    cfg = {'object_id': 'paperbox', 'pose_topic': '/pose_tracker/object_poses',
           'observation_camera': 'head', 'auto_prompt_image_topic': '/camera/head/color/image_raw'}
    prompt = module.ManualPrompt(Node(), cfg)
    prompt.begin()
    prompt.registered = True
    data = {'token': prompt.token, 'box': [1, 2, 10, 20], 'image_topic': '/camera/right/color/image_raw'}
    prompt.on_box(SimpleNamespace(data=json.dumps(data)))
    assert prompt.box is None
    data['image_topic'] = cfg['auto_prompt_image_topic']
    prompt.on_box(SimpleNamespace(data=json.dumps(data)))
    assert prompt.box == [1, 2, 10, 20]

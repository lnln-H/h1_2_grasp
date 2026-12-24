import ast
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest


def method():
    path = Path(__file__).resolve().parents[1] / 'realworld/grasp/real_grasp.py'
    tree = ast.parse(path.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Deployment')
    fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'publish_hand_targets')
    module = ast.Module(body=[fn], type_ignores=[])
    ns = {'check_hand_target': lambda value, size: np.asarray(value).copy()}
    exec(compile(module, str(path), 'exec'), ns)
    return ns['publish_hand_targets']


def test_open_left_preserves_right_and_fault_stops_publication():
    sent = []
    d = NS(stage='CLOSE', operator=NS(phase='POLICY', grasp_enabled=True), last_hand_publish=0., hand_command=None,
           hand=(np.full(12, .4), None), hand_received=1., cfg={'interface_checks_enabled': True},
           hand_health=lambda: None, node=NS(count_publishers=lambda _: 1, count_subscribers=lambda _: 1),
           controller=NS(send_hand_cmd=lambda **kw: sent.append(kw)))
    publish = method()
    publish(d, 1.1)
    assert sent == [dict(left=[1., 1., 1., 1., 1., 0.], right=[.4] * 6)]
    d.stage = 'FAULT_HOLD'
    publish(d, 2.)
    assert len(sent) == 1


def test_no_hand_command_with_stale_initial_feedback_or_competing_publisher():
    d = NS(stage='STAND', operator=NS(phase='WAIT_POLICY', grasp_enabled=False), last_hand_publish=0., hand_command=None,
           hand=(np.ones(12), None), hand_received=0., cfg={'interface_checks_enabled': True},
           hand_health=lambda: None, node=NS(count_publishers=lambda _: 2, count_subscribers=lambda _: 1),
           controller=NS(send_hand_cmd=lambda **kw: pytest.fail('unexpected command')))
    publish = method()
    publish(d, 1.)
    assert d.hand_command is None
    d.hand_received = 1.
    with pytest.raises(RuntimeError, match='competing'):
        publish(d, 1.)


@pytest.mark.parametrize('phase,stage,grasp', [
    ('DEFAULT_TRANSITION', 'DEFAULT_TRANSITION', False),
    ('WAIT_POLICY', 'WAIT_POLICY', False),
    ('POLICY', 'STAND', False),
])
def test_both_hands_open_in_default_and_after_finish(phase, stage, grasp):
    sent = []
    d = NS(stage=stage, operator=NS(phase=phase, grasp_enabled=grasp), last_hand_publish=0.,
           hand_command=np.full(12, .4), cfg={'interface_checks_enabled': True},
           hand_health=lambda: None, node=NS(count_publishers=lambda _: 1, count_subscribers=lambda _: 1),
           controller=NS(send_hand_cmd=lambda **kw: sent.append(kw)))
    method()(d, 1.)
    assert sent == [dict(left=[1., 1., 1., 1., 1., 0.], right=[1., 1., 1., 1., 1., 0.])]


@pytest.mark.parametrize('stage', ['TASK_STARTING', 'STAND_SETTLE', 'HANDS_TO_CHEST',
                                   'VISION_OBSERVE', 'VISION_READY', 'FINISH_OPEN', 'FINISH_OBSERVE'])
def test_non_grasp_stages_open_both_hands(stage):
    sent = []
    d = NS(stage=stage, operator=NS(phase='POLICY', grasp_enabled=True), last_hand_publish=0.,
           hand_command=np.full(12, .4), cfg={'interface_checks_enabled': True},
           hand_health=lambda: None, node=NS(count_publishers=lambda _: 1, count_subscribers=lambda _: 1),
           controller=NS(send_hand_cmd=lambda **kw: sent.append(kw)))
    method()(d, 1.)
    assert sent == [dict(left=[1., 1., 1., 1., 1., 0.], right=[1., 1., 1., 1., 1., 0.])]


def test_left_closes_only_selected_hand():
    sent = []
    d = NS(stage='CLOSE', operator=NS(phase='POLICY'), last_hand_publish=0.,
           hand_command=np.full(12, .4), cfg={'grasp_side': 'left', 'interface_checks_enabled': False},
           hand_health=lambda: None, controller=NS(send_hand_cmd=lambda **kw: sent.append(kw)))
    method()(d, 1.)
    assert sent == [dict(left=[.4]*6, right=[1., 1., 1., 1., 1., 0.])]


def test_taught_pair_reflects_in_object_frame_without_changing_source():
    from scipy.spatial.transform import Rotation
    from h1_2_wbc.poses import load_grasp_pose
    root = Path(__file__).resolve().parents[1]
    path = root / 'realworld/grasp/tasks/silver_block/taught/pair_20261127_171409_676043.json'
    source = load_grasp_pose(path)
    left = source.for_left_hand()
    def matrix(q):
        return Rotation.from_quat(np.roll(q, -1)).as_matrix()
    for key in ('pregrasp', 'wrist'):
        pos = key + '_position_in_object'
        rot = key + '_quaternion_in_object'
        point = np.array([.01, .02, -.03])
        original = getattr(source, pos) + matrix(getattr(source, rot)) @ point
        reflected = getattr(left, pos) + matrix(getattr(left, rot)) @ (point * [-1, 1, 1])
        np.testing.assert_allclose(reflected, original * [1, -1, 1], atol=1e-10)
    assert all(k.startswith('left_') for k in left.closed_fingers)
    assert all(k.startswith('right_') for k in source.closed_fingers)

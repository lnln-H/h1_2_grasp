"""Exercise direct real hand commands while retaining simulation interpolation."""
from types import SimpleNamespace
import numpy as np
import pytest

from h1_2_wbc.tasks.grasp.execution import GraspExecutionMixin
from grasp_core import check_hand_target


class Config(dict):
    __getattr__ = dict.__getitem__


class Motion:
    def set_hand_targets(self, targets):
        self.targets = targets


@pytest.mark.parametrize(('enabled', 'expected'), [(False, 1.0), (True, 0.25)])
def test_close_targets_respect_hand_transition_mode(enabled, expected):
    task = GraspExecutionMixin()
    task.cfg = Config(close_seconds=4.0, hand_interpolation_enabled=enabled)
    task.motion = Motion()
    task.approach_fingers = {'index': 0.0}
    task.closed_fingers = {'index': 1.0}
    task._linear_close_saved_hand(1.0)
    assert task.motion.targets == {'index': expected}


def test_direct_hand_command_rejects_invalid_values():
    np.testing.assert_array_equal(check_hand_target([0, .2, .4, .6, .8, 1], 6), [0, .2, .4, .6, .8, 1])
    for invalid in ([0] * 5, [0] * 5 + [float('nan')], [0] * 5 + [1.01]):
        with pytest.raises(ValueError):
            check_hand_target(invalid, 6)

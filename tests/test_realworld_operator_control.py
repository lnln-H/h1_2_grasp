"""Offline remote packets and deployment routing; no ROS or actuator calls."""
from pathlib import Path
import struct
import sys
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'realworld' / 'grasp'))
from operator_control import (  # noqa: E402
    A, F1, L1, L2, UP, DOWN, LEFT, RIGHT, Y, DIRECTION_STEPS, OperatorControl, mask,
)
from real_grasp import Deployment, GraspTaskFailed  # noqa: E402


class FinishFailureTests(unittest.TestCase):
    def test_finish_failure_is_not_discarded(self):
        deployment = Deployment.__new__(Deployment)
        deployment.stage = 'FINISH_LOWER'
        deployment.stand_only = False
        deployment.hand_health = lambda: None
        deployment.finish_requested = True
        deployment.task_generation = deployment.future_generation = 1
        deployment.future = Future()
        deployment.future.set_result((object(), SimpleNamespace(
            stage='FAILED', failed=True, reason='FINISH_LOWER: finish arm waypoint did not converge')))
        deployment.observe_visualization = SimpleNamespace(update=lambda adapter: None)
        with self.assertRaisesRegex(GraspTaskFailed, 'finish arm waypoint did not converge'):
            deployment.grasp_tick(1.0, 0.02)


def packet(buttons=0, lx=0., ly=0., rx=0.):
    data = bytearray(40)
    struct.pack_into('<H', data, 2, buttons)
    struct.pack_into('<fff', data, 4, lx, rx, 0.)
    struct.pack_into('<f', data, 20, ly)
    return data


class RemoteWalkingTests(unittest.TestCase):
    def setUp(self):
        self.remote = OperatorControl()
        self.remote.phase = 'POLICY'
        self.remote.move_enabled = True
        self.now = 10.
        self.send()
        self.remote.command(self.now)  # neutral-stick gate

    def send(self, buttons=0, **axes):
        self.now += .02
        self.remote.packet(packet(buttons, **axes), self.now)

    def consume(self):
        while self.remote.events:
            event, _ = self.remote.events.popleft()
            if event in DIRECTION_STEPS:
                self.remote.step_walk(event, self.now)

    def press(self, bit):
        self.send()
        self.send(mask(bit))
        self.consume()

    def assert_command(self, expected):
        np.testing.assert_allclose(self.remote.command(self.now), expected, atol=1e-7)

    def test_each_direction_and_reverse(self):
        for bit, expected in ((UP, [.05, 0, 0]), (DOWN, [0, 0, 0]),
                              (LEFT, [0, .05, 0]), (RIGHT, [0, 0, 0])):
            self.press(bit)
            self.assert_command(expected)
        self.press(DOWN)
        self.press(RIGHT)
        self.assert_command([-.05, -.05, 0])

    def test_hold_counts_once_and_release_retains_speed(self):
        self.press(UP)
        for _ in range(60):
            self.send(mask(UP))
            self.consume()
            self.assert_command([.05, 0, 0])
        self.send()
        self.assert_command([.05, 0, 0])
        self.press(UP)
        self.assert_command([.1, 0, 0])

    def test_axis_and_diagonal_speed_limits(self):
        for _ in range(10):
            self.press(UP)
        self.assert_command([.5, 0, 0])
        for bit in (LEFT, DOWN, RIGHT, UP) * 10:
            self.press(bit)
            self.assertLessEqual(np.linalg.norm(self.remote.command(self.now)[:2]), .50000004)

    def test_joystick_speed_limit(self):
        self.send(ly=1., lx=1.)
        command = self.remote.command(self.now)
        self.assertAlmostEqual(float(np.linalg.norm(command[:2])), 0.5, places=6)

    def test_chord_release_is_not_another_press(self):
        self.press(UP)
        self.send(mask(L1, UP))
        self.send(mask(UP))
        self.consume()
        self.assert_command([.05, 0, 0])

    def test_f1_clears_pending_steps_and_all_axes(self):
        self.send(mask(UP))  # event queued, servo has not handled it yet
        self.send(mask(F1, UP), lx=1., ly=1., rx=1.)
        self.consume()
        self.assert_command([0, 0, 0])
        self.send(mask(UP), lx=1., ly=1., rx=1.)  # release F1 with Up held
        self.consume()
        self.assert_command([0, 0, 0])
        self.press(UP)
        self.assert_command([.05, 0, 0])

    def test_f1_exits_teaching_hold(self):
        self.send(mask(L2, Y))
        self.send(mask(F1))
        self.assertFalse(self.remote.teach_held)

    def test_step_mode_does_not_add_joystick_velocity(self):
        self.press(LEFT)
        self.send(lx=1., ly=1., rx=1.)
        self.assert_command([0, .05, 0])

    def test_timeout_clears_speed_and_held_reconnect_does_not_step(self):
        self.press(UP)
        self.now += .6
        self.assert_command([0, 0, 0])
        self.send(mask(UP))
        self.consume()
        self.assert_command([0, 0, 0])
        self.send(mask(UP))
        self.consume()
        self.assert_command([0, 0, 0])
        self.press(UP)
        self.assert_command([.05, 0, 0])

    def test_gap_between_packets_also_discards_speed(self):
        self.press(UP)
        self.now += .6
        self.send(mask(LEFT))
        self.consume()
        self.assert_command([0, 0, 0])

    def test_enable_centering_and_grasp_gates(self):
        for attr, value in (('phase', 'WAIT_START'), ('move_enabled', False),
                            ('joystick_ready', False), ('grasp_enabled', True)):
            with self.subTest(attr=attr):
                old = getattr(self.remote, attr)
                setattr(self.remote, attr, value)
                self.press(UP)
                self.assertFalse(self.remote.step_mode)
                setattr(self.remote, attr, old)

    def test_stop_chord_has_priority(self):
        self.press(UP)
        self.send(mask(L2, UP, LEFT, F1))
        self.assertTrue(self.remote.stop_pending)
        self.assert_command([0, 0, 0])
        self.assertFalse(self.remote.events)

    def test_invalid_packets_clear_latched_speed(self):
        for data in (b'', packet(ly=float('nan'))):
            self.press(UP)
            with self.assertRaises(ValueError):
                self.remote.packet(data, self.now)
            self.assertFalse(self.remote.step_mode)
            np.testing.assert_array_equal(self.remote.step_velocity, [0, 0])

    def test_reset_and_enable_policy_clear_speed(self):
        self.press(UP)
        self.remote.enable_policy()
        self.assert_command([0, 0, 0])
        self.assertFalse(self.remote.step_mode)
        self.remote.reset()
        self.assertEqual(self.remote.phase, 'WAIT_START')

    def test_deployment_routes_calibration_and_walking(self):
        deploy = Deployment.__new__(Deployment)
        deploy.operator = self.remote
        deploy.debug_ready = lambda now: True
        deploy.log = lambda *args: None
        selected = []
        deploy.calibration_select = lambda direction, now: selected.append(direction)
        deploy.calibration_active = True
        for bit in (UP, DOWN, LEFT, RIGHT):
            self.send()
            self.send(mask(bit))
            deploy.operator_tick(self.now)
        self.assertEqual(selected, [1, -1])
        self.assert_command([0, 0, 0])
        deploy.calibration_active = False
        self.send()
        self.send(mask(UP))
        deploy.operator_tick(self.now)
        self.assert_command([.05, 0, 0])
        self.send()
        self.send(mask(A))
        deploy.operator_tick(self.now)
        self.assertFalse(self.remote.move_enabled)
        self.assertFalse(self.remote.step_mode)


class BodyFeedbackTests(unittest.TestCase):
    def test_missing_and_stale_feedback_are_rejected(self):
        deployment = Deployment.__new__(Deployment)
        deployment.state = None
        with self.assertRaisesRegex(RuntimeError, 'missing'):
            deployment.body_health()
        deployment.state = {'received': 10.0}
        with patch('real_grasp.time.monotonic', return_value=10.2):
            deployment.body_health()
        with patch('real_grasp.time.monotonic', return_value=10.3):
            with self.assertRaisesRegex(RuntimeError, 'stale'):
                deployment.body_health()

    def test_stale_feedback_skips_control_until_fresh(self):
        deployment = Deployment.__new__(Deployment)
        deployment.state = {'received': 10.0}
        deployment.operator = OperatorControl()
        deployment.operator.phase = 'POLICY'
        deployment.cfg = {'runtime_error_policy': 'hold_last'}
        deployment.q_command = deployment.hand_command = None
        cycles, errors = [], []
        deployment.control_tick = lambda now, dt: cycles.append(now)
        deployment._report_cycle_error = errors.append
        with patch('real_grasp.time.monotonic', return_value=10.3):
            deployment._control_cycle(10.3, 0.02)
        self.assertEqual(cycles, [])
        self.assertEqual(len(errors), 1)
        deployment.state['received'] = 10.4
        with patch('real_grasp.time.monotonic', return_value=10.4):
            deployment._control_cycle(10.4, 0.02)
        self.assertEqual(cycles, [10.4])


if __name__ == '__main__':
    unittest.main()

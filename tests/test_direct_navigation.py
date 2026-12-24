import math
import json
import time
from collections import deque
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
import yaml

from realworld.localization.direct_navigation import DirectNavigation, load_navigation_config

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'realworld' / 'grasp'))
from operator_control import OperatorControl
from real_grasp import Deployment


def make_nav():
    return DirectNavigation({**load_navigation_config(), 'settle_time_s': 0.2})


def test_turn_walk_arrive_and_cancel():
    nav = make_nav()
    nav.start(1., 0., math.pi / 2)
    assert nav.command((0., 0., math.pi / 2), 0., 1.) == (0., 0., -0.3)
    assert nav.command((0., 0., 0.), 0., 1.1) == (0., 0., 0.)
    assert nav.command((0., 0., 0.), 0., 1.31) == (0.3, 0., 0.)
    assert nav.command((0.9, 0., 0.), 0., 1.4) == (0., 0., 0.)
    assert nav.command((0.9, 0., 0.), 0., 1.61) == (0., 0., 0.3)
    assert nav.phase == 'final_turn'
    assert nav.command((0.9, 0., math.pi / 2), 0., 1.7) == (0., 0., 0.)
    assert nav.goal is not None
    assert nav.command((0.9, 0., math.pi / 2), 0., 1.91) == (0., 0., 0.)
    assert nav.goal is None
    assert nav.result == 'reached'
    nav.start(1., 0., 0.)
    nav.stop()
    assert nav.command((0., 0., 0.), 0., 2.) == (0., 0., 0.)


def test_stale_pose_cancels_without_automatic_restart():
    nav = make_nav()
    nav.start(1., 0., 0.)
    assert nav.command((0., 0., 0.), 0.6, 1.) == (0., 0., 0.)
    assert nav.result == 'pose_lost'
    assert nav.command((0., 0., 0.), 0., 1.1) == (0., 0., 0.)


def test_invalid_goal_and_speed_rejected():
    nav = make_nav()
    with pytest.raises(ValueError):
        nav.start(float('nan'), 0., 0.)
    with pytest.raises(ValueError):
        nav.start(0., 0., float('nan'))
    with pytest.raises(ValueError):
        DirectNavigation({**load_navigation_config(), 'forward_speed_mps': 0.6})


def test_yaml_values_drive_navigation_and_policy_cap(tmp_path):
    config = load_navigation_config()
    config.update(forward_speed_mps=0.2, max_yaw_rate_rad_s=0.25,
                  arrival_radius_m=0.2, initial_heading_tolerance_rad=0.2,
                  final_heading_tolerance_rad=0.05, realign_threshold_rad=0.6,
                  final_turn_cancel_distance_m=0.3, pose_timeout_s=0.3, settle_time_s=0.2)
    path = tmp_path / 'navigation.yaml'
    path.write_text(yaml.safe_dump(config))
    nav = DirectNavigation(load_navigation_config(path), policy_yaw_limit=0.1)
    nav.start(1., 0., math.pi / 2)
    assert nav.command((0., 0., math.pi / 2), 0., 1.) == (0., 0., -0.1)
    assert nav.command((0., 0., 0.), 0., 1.1) == (0., 0., 0.)
    assert nav.command((0., 0., 0.), 0., 1.31) == (0.2, 0., 0.)
    assert nav.command((.85, 0., math.pi / 2 - .1), 0., 1.4) == (0., 0., 0.)
    assert nav.command((.85, 0., math.pi / 2 - .1), 0., 1.61) == (0., 0., 0.1)
    assert nav.command((.85, 0., math.pi / 2 - .03), 0., 1.7) == (0., 0., 0.)
    assert nav.command((.85, 0., math.pi / 2 - .03), 0., 1.91) == (0., 0., 0.)
    nav.start(1., 0., 0.)
    assert nav.command((0., 0., 0.), .31, 2.) == (0., 0., 0.)


@pytest.mark.parametrize('key,value', [
    ('forward_speed_mps', .51), ('max_yaw_rate_rad_s', .31),
    ('pose_timeout_s', .51), ('arrival_radius_m', float('nan')),
    ('initial_heading_tolerance_rad', True), ('realign_threshold_rad', 'same_as_initial'),
    ('final_turn_cancel_distance_m', .1),
])
def test_invalid_yaml_is_rejected(tmp_path, key, value):
    data = load_navigation_config()
    data[key] = data['initial_heading_tolerance_rad'] if value == 'same_as_initial' else value
    path = tmp_path / 'navigation.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        load_navigation_config(path)


def test_missing_or_unknown_parameter_rejected(tmp_path):
    data = load_navigation_config()
    del data['arrival_radius_m']
    data['arival_radius_m'] = .15
    path = tmp_path / 'navigation.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        load_navigation_config(path)


def test_pc3_start_stop_replay_and_manual_gate():
    deploy = Deployment.__new__(Deployment)
    deploy.navigation = make_nav()
    deploy.nav_session = None
    deploy.nav_stopped_sessions = deque(maxlen=100)
    deploy.nav_pose = (0., 0., 0.)
    deploy.nav_pose_at = time.monotonic()
    deploy.state = {'received': time.monotonic()}
    deploy.stage = 'STAND'
    deploy.operator = OperatorControl()
    deploy.operator.phase = 'POLICY'
    deploy.operator.received = time.monotonic()
    deploy.node = SimpleNamespace(count_publishers=lambda topic: 1)

    def send(action, session='one', **kw):
        deploy.on_nav_control(SimpleNamespace(data=json.dumps(
            {'action': action, 'session': session, 'time': time.time(), **kw})))

    send('start_heading', x=1., y=0., yaw=0.)
    assert deploy.nav_session == 'one'
    assert deploy.navigation.command(deploy.nav_pose, 0., 1.)[0] == 0.
    assert deploy.navigation.command(deploy.nav_pose, 0., 1.21)[0] == 0.3
    send('stop')
    assert deploy.nav_session is None
    assert deploy.navigation.command(deploy.nav_pose, 0., 1.3) == (0., 0., 0.)
    send('start_heading', x=1., y=0., yaw=0.)  # delayed start from stopped session
    assert deploy.nav_session is None
    deploy.operator.move_enabled = True
    send('stop', session='unused')
    assert deploy.operator.move_enabled  # stopping idle navigation leaves manual control alone
    send('start_heading', session='two', x=1., y=0., yaw=0.)
    assert deploy.nav_session is None
    deploy.operator.move_enabled = False
    send('start_heading', session='two', x=1., y=0., yaw=0.)
    assert deploy.nav_session == 'two'


def test_final_yaw_wrap_and_drift_cancel():
    nav = make_nav()
    nav.start(1., 0., -math.pi + .02)
    assert nav.command((.95, 0., math.pi - .02), 0., 1.) == (0., 0., 0.)
    assert nav.command((.95, 0., math.pi - .02), 0., 1.21) == (0., 0., 0.)
    assert nav.command((.95, 0., math.pi - .02), 0., 1.42) == (0., 0., 0.)
    assert nav.goal is None
    nav.start(1., 0., math.pi / 2)
    assert nav.command((.95, 0., 0.), 0., 2.) == (0., 0., 0.)
    assert nav.command((.95, 0., 0.), 0., 2.21) == (0., 0., .3)
    assert nav.command((.70, 0., 0.), 0., 2.22) == (0., 0., 0.)
    assert nav.goal is None
    assert nav.result == 'position_drift'


def test_settle_requires_new_samples_and_resets_outside_tolerance():
    nav = make_nav()
    nav.start(1., 0., 0.)
    for _ in range(20):
        assert nav.command((0., 0., 0.), 0., 10.) == (0., 0., 0.)
    assert nav.phase == 'turn'
    assert nav.command((0., 0., .2), 0., 10.1)[2] < 0
    assert nav.command((0., 0., 0.), 0., 10.2) == (0., 0., 0.)
    assert nav.command((0., 0., 0.), 0., 10.39) == (0., 0., 0.)
    assert nav.command((0., 0., 0.), 0., 10.41)[0] == .3
    assert nav.command((.95, 0., 0.), 0., 10.5) == (0., 0., 0.)
    assert nav.command((.7, 0., 0.), 0., 10.6)[0] == .2
    assert nav.command((.95, 0., 0.), 0., 10.7) == (0., 0., 0.)
    assert nav.command((.95, 0., 0.), 0., 10.91) == (0., 0., 0.)
    assert nav.phase == 'final_turn'
    assert nav.command((.95, 0., .2), 0., 11.)[2] < 0
    assert nav.command((.95, 0., 0.), 0., 11.1) == (0., 0., 0.)
    assert nav.goal is not None
    assert nav.command((.95, 0., 0.), 0., 11.31) == (0., 0., 0.)
    assert nav.goal is None


def test_old_start_without_heading_is_ignored():
    deploy = Deployment.__new__(Deployment)
    deploy.navigation = make_nav()
    deploy.nav_session = None
    deploy.on_nav_control(SimpleNamespace(data=json.dumps(
        {'action': 'start', 'session': 'old', 'time': time.time(), 'x': 1., 'y': 0.})))
    assert deploy.nav_session is None


def test_grasp_mode_rejects_navigation_when_not_standing():
    deploy = Deployment.__new__(Deployment)
    deploy.navigation = make_nav()
    deploy.nav_session = None
    deploy.nav_stopped_sessions = deque(maxlen=100)
    deploy.nav_pose = (0., 0., 0.)
    deploy.nav_pose_at = time.monotonic()
    deploy.state = {'received': time.monotonic()}
    deploy.operator = OperatorControl()
    deploy.operator.phase = 'POLICY'
    deploy.operator.received = time.monotonic()
    deploy.node = SimpleNamespace(count_publishers=lambda topic: 1)
    message = SimpleNamespace(data=json.dumps({'action': 'start_heading', 'session': 's',
                                               'time': time.time(), 'x': 1., 'y': 0., 'yaw': 0.}))
    for stage in ('FAULT_HOLD', 'TASK_FINISHING', 'RETURN_DEFAULT'):
        deploy.stage = stage
        deploy.on_nav_control(message)
        assert deploy.nav_session is None
    deploy.stage = 'STAND'
    deploy.on_nav_control(message)
    assert deploy.nav_session == 's'


@pytest.mark.parametrize('event', ['TOGGLE_GRASP', 'RESET'])
def test_grasp_key_during_navigation_only_cancels(event):
    deploy = Deployment.__new__(Deployment)
    deploy.navigation = make_nav()
    deploy.navigation.start(1., 0., 0.)
    deploy.nav_session = 's'
    deploy.nav_stopped_sessions = deque(maxlen=100)
    deploy.exit_requested = False
    deploy.operator = OperatorControl()
    deploy.operator.phase = 'POLICY'
    deploy.operator.received = 10.
    deploy.operator.events.append((event, 10.))
    deploy.log = lambda *args: None
    handled = []
    def operator_tick(now):
        handled.extend(deploy.operator.events)
        deploy.operator.phase = 'WAIT_START'
    deploy.operator_tick = operator_tick
    deploy.control_tick(10., .02)
    assert handled == []
    assert deploy.nav_session is None
    assert deploy.navigation.result == 'cancelled'


def test_grasp_cannot_start_while_walking_or_navigating():
    deploy = Deployment.__new__(Deployment)
    deploy.navigation = make_nav()
    deploy.nav_session = 'active'
    deploy.operator = OperatorControl()
    deploy.stage = 'STAND'
    with pytest.raises(RuntimeError, match='Stop navigation'):
        deploy.begin_grasp()
    deploy.nav_session = None
    deploy.operator.move_enabled = True
    with pytest.raises(RuntimeError, match='Stop navigation'):
        deploy.begin_grasp()


def test_navigation_completion_result_survives_session_cleanup():
    deploy = Deployment.__new__(Deployment)
    deploy.navigation = make_nav()
    deploy.navigation.start(1., 0., 0.)
    deploy.navigation.stop('reached')
    deploy.nav_session = 's'
    deploy.nav_stopped_sessions = deque(maxlen=100)
    deploy.operator = OperatorControl()
    deploy.cancel_navigation()
    assert deploy.nav_session is None
    assert deploy.navigation.result == 'reached'


def test_configured_half_second_settle():
    nav = DirectNavigation()
    nav.start(1., 0., 0.)
    assert nav.command((0., 0., 0.), 0., 1.) == (0., 0., 0.)
    assert nav.command((0., 0., 0.), 0., 1.49) == (0., 0., 0.)
    assert nav.command((0., 0., 0.), 0., 1.51) == (0.3, 0., 0.)


def test_fine_speed_latches_and_resets_for_next_goal():
    nav = make_nav()
    nav.start(1., 0., 0.)
    assert nav.command((0., 0., 0.), 0., 1.) == (0., 0., 0.)
    assert nav.command((0., 0., 0.), 0., 1.21)[0] == .3
    assert nav.command((.61, 0., 0.), 0., 1.3)[0] == .2
    assert nav.command((.5, 0., 0.), 0., 1.4)[0] == .2
    nav.stop()
    nav.start(1., 0., 0.)
    assert nav.command((0., 0., 0.), 0., 2.) == (0., 0., 0.)
    assert nav.command((0., 0., 0.), 0., 2.21)[0] == .3


@pytest.mark.parametrize('key,value', [('fine_speed_mps', .31), ('fine_distance_m', .1)])
def test_invalid_fine_parameters_rejected(key, value):
    with pytest.raises(ValueError):
        DirectNavigation({**load_navigation_config(), key: value})

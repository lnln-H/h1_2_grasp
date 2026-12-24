"""Pure direct-to-goal controller. Does not subscribe, publish, or control hardware."""
import math
from pathlib import Path

import yaml


CONFIG_PATH = Path(__file__).with_name('navigation.yaml')
PARAMETERS = {
    'forward_speed_mps', 'fine_speed_mps', 'fine_distance_m', 'max_yaw_rate_rad_s', 'arrival_radius_m',
    'initial_heading_tolerance_rad', 'final_heading_tolerance_rad',
    'realign_threshold_rad', 'final_turn_cancel_distance_m', 'settle_time_s', 'pose_timeout_s',
}


def load_navigation_config(path=CONFIG_PATH):
    path = Path(path)
    try:
        data = yaml.safe_load(path.read_text())
    except yaml.YAMLError as exc:
        raise ValueError(f'Invalid navigation YAML {path}: {exc}') from exc
    return validate_navigation_config(data, str(path))


def validate_navigation_config(data, source='provided config'):
    if not isinstance(data, dict) or set(data) != PARAMETERS:
        raise ValueError(f'Navigation config {source} must contain exactly: {sorted(PARAMETERS)}')
    for key, value in data.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'Navigation parameter {key} must be a finite positive number')
    if data['forward_speed_mps'] > 0.5 or data['max_yaw_rate_rad_s'] > 0.3 or data['pose_timeout_s'] > 0.5:
        raise ValueError('Navigation speed, yaw rate, or pose timeout exceeds its safety limit')
    if data['fine_speed_mps'] > data['forward_speed_mps'] or data['fine_distance_m'] <= data['arrival_radius_m']:
        raise ValueError('Fine speed must not exceed forward speed, and fine distance must exceed arrival radius')
    if not (data['initial_heading_tolerance_rad'] < data['realign_threshold_rad'] <= math.pi
            and data['final_heading_tolerance_rad'] <= math.pi):
        raise ValueError('Invalid navigation heading tolerances')
    if data['final_turn_cancel_distance_m'] <= data['arrival_radius_m']:
        raise ValueError('Final-turn cancellation distance must exceed arrival radius')
    return {key: float(value) for key, value in data.items()}


class DirectNavigation:
    def __init__(self, config=None, *, policy_yaw_limit=0.3):
        config = load_navigation_config() if config is None else validate_navigation_config(config)
        if not math.isfinite(policy_yaw_limit) or policy_yaw_limit <= 0:
            raise ValueError('Invalid policy yaw limit')
        self.speed = config['forward_speed_mps']
        self.fine_speed = config['fine_speed_mps']
        self.fine_distance = config['fine_distance_m']
        self.yaw_limit = min(config['max_yaw_rate_rad_s'], policy_yaw_limit)
        self.arrival_radius = config['arrival_radius_m']
        self.pose_timeout = config['pose_timeout_s']
        self.initial_heading_tolerance = config['initial_heading_tolerance_rad']
        self.final_heading_tolerance = config['final_heading_tolerance_rad']
        self.realign_threshold = config['realign_threshold_rad']
        self.final_turn_cancel_distance = config['final_turn_cancel_distance_m']
        self.settle_time = config['settle_time_s']
        self.goal = None
        self.phase = 'idle'
        self.result = None
        self.fine_active = False
        self._clear_settle()

    def _clear_settle(self):
        self.settle_stage = None
        self.settle_since = None
        self.settle_last_stamp = None

    def _settled(self, stage, stamp):
        if self.settle_stage != stage or stamp < self.settle_last_stamp:
            self.settle_stage = stage
            self.settle_since = self.settle_last_stamp = stamp
            return False
        if stamp == self.settle_last_stamp:
            return False  # Re-reading one ROS message never advances the timer.
        self.settle_last_stamp = stamp
        return stamp - self.settle_since >= self.settle_time

    def start(self, x, y, yaw):
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            raise ValueError('Goal must be finite')
        self.goal = (x, y, math.atan2(math.sin(yaw), math.cos(yaw)))
        self.phase = 'turn'
        self.result = None
        self.fine_active = False
        self._clear_settle()

    def stop(self, reason='cancelled'):
        self.goal = None
        self.phase = 'idle'
        self.result = reason
        self.fine_active = False
        self._clear_settle()

    def command(self, pose, pose_age, sample_stamp):
        if self.goal is None:
            return (0., 0., 0.)
        if (pose is None or sample_stamp is None or not math.isfinite(sample_stamp) or
                not math.isfinite(pose_age) or pose_age < 0 or
                pose_age > self.pose_timeout or len(pose) != 3 or
                not all(math.isfinite(v) for v in pose)):
            self.stop('pose_lost')
            return (0., 0., 0.)
        x, y, yaw = pose
        dx, dy = self.goal[0] - x, self.goal[1] - y
        distance = math.hypot(dx, dy)
        if distance <= self.fine_distance:
            self.fine_active = True
        if self.phase == 'final_turn':
            if distance > self.final_turn_cancel_distance:
                self.stop('position_drift')
                return (0., 0., 0.)
        elif distance <= self.arrival_radius:
            if not self._settled('position', sample_stamp):
                return (0., 0., 0.)
            self.phase = 'final_turn'
            self._clear_settle()
        elif self.settle_stage == 'position':
            self._clear_settle()
        if self.phase == 'final_turn':
            error = math.atan2(math.sin(self.goal[2] - yaw), math.cos(self.goal[2] - yaw))
            if abs(error) <= self.final_heading_tolerance:
                if self._settled('final_heading', sample_stamp):
                    self.stop('reached')
                return (0., 0., 0.)
            self._clear_settle()
            return (0., 0., max(-self.yaw_limit, min(self.yaw_limit, error)))
        error = math.atan2(math.sin(math.atan2(dy, dx) - yaw),
                           math.cos(math.atan2(dy, dx) - yaw))
        if self.phase == 'turn' and abs(error) <= self.initial_heading_tolerance:
            if not self._settled('initial_heading', sample_stamp):
                return (0., 0., 0.)
            self.phase = 'walk'
            self._clear_settle()
        elif self.phase == 'walk' and abs(error) > self.realign_threshold:
            self.phase = 'turn'
            self._clear_settle()
        elif self.phase == 'turn':
            self._clear_settle()
        yaw_command = max(-self.yaw_limit, min(self.yaw_limit, error))
        return ((self.fine_speed if self.fine_active else self.speed) if self.phase == 'walk' else 0., 0., yaw_command)

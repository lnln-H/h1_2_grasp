#!/usr/bin/env python3
"""H1-2: 50 Hz standing policy + online FoundationPose/ArmIK manipulation.

Default --check is entirely offline. --preflight subscribes only.
Only --execute calls control services or publishes actuator commands.
"""
from __future__ import annotations

import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import signal
import sys
import time

HERE = Path(__file__).resolve().parent
from operator_control import OperatorControl
from calibration_motion import load_waypoints
from selector_process import SelectorPool


class DebugNotReady(RuntimeError):
    """Recoverable ownership condition: print and wait instead of exiting."""


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=HERE / 'config.yaml')
    parser.add_argument('--sim-root', type=Path, default=HERE.parents[1])
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--check', action='store_true', help='Offline imports, model and inference check (default)')
    group.add_argument('--preflight', action='store_true', help='Read-only ROS readiness check; no commands')
    group.add_argument('--execute', action='store_true', help='Listen for manual startup keys; never auto-start control')
    parser.add_argument('--stand-only', action='store_true', help='Disable grasp; keep manual policy/teleop controls')
    return parser.parse_args()


class Deployment:
    def __init__(self, cfg, policy, stand_only):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from unitree_hg.msg import LowState
        from unitree_go.msg import MotorStates
        from whole_body_controller import H1_2WholeBodyController

        self.ros = rclpy
        self.cfg, self.policy, self.stand_only = cfg, policy, stand_only
        self.operator = OperatorControl(cfg['max_yaw'])
        self.node = rclpy.create_node('h1_2_real_grasp')
        self.controller = H1_2WholeBodyController(self.node, control_frequency=50, interpolation_order=0)
        self.kin = Kinematics(cfg)
        self.worker_kin = None if stand_only else Kinematics(cfg)
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='grasp-tracking-ik')
        self.selector_pool = None
        self.selector_future = None
        self.selector_startup_reported = None
        self.vision_object = None
        self.selected_open = None
        self.selected_closed = None
        self.future = None
        self.last_ik = 0.0
        self.last_hand_publish = 0.0
        self.history = deque(maxlen=1000)
        self.state = None
        self.hand = None
        self.hand_fault = None
        self.vision = None
        self.vision_fault = 'No trusted FoundationPose estimate received'
        self.auto_prompt_target_present = False
        self.observe_warning_at = float('-inf')
        self.observe_warning_reason = None
        self.exit_requested = False
        self.stop_attempted = False
        self.start_attempted = False
        self.stage = 'PREFLIGHT'
        self.stage_started = time.monotonic()
        self.q_command = None
        self.hand_command = None
        self.frozen_goal = None
        self.locked_grasp_goal = None
        self.execution_grasp_goal = None
        self.execution_up = None
        self.vision_arm_reference = None
        self.grasp_posture_reference = None
        self.selector_pelvis_foot = None
        self.last_visual_goal = None
        self.teach_active = False
        self.teach_stale_warned = False
        self.calibration_active = False
        self.calibration_index = -1
        self.calibration_names = ()
        self.calibration_points = None
        self.calibration_goal = None
        self.subscriptions = [
            self.node.create_subscription(LowState, '/lowstate', self.on_body, qos_profile_sensor_data),
            self.node.create_subscription(LowState, cfg['remote_topic'], self.on_remote, qos_profile_sensor_data),
        ]
        self.vision_available = False
        self.auto_prompt = None
        if not stand_only:
            self.subscriptions.append(self.node.create_subscription(
                MotorStates, '/inspire/state', self.on_hand, qos_profile_sensor_data))
            try:
                from pose_tracker_msgs.msg import TrackedObjectArray
                self.subscriptions.append(self.node.create_subscription(
                    TrackedObjectArray, cfg['pose_topic'], self.on_pose, qos_profile_sensor_data))
                self.vision_available = True
                if cfg.get('auto_prompt_enabled', False):
                    from auto_prompt_ros import AutomaticPrompt
                    self.auto_prompt = AutomaticPrompt(self.node, cfg)
            except ImportError:
                print('Grasp unavailable: pose_tracker_msgs is not loaded; manual policy gates remain available.', flush=True)

    def on_body(self, msg):
        if len(msg.motor_state) < 27:
            self.state = None
            return
        q = np.array([m.q for m in msg.motor_state[:27]], dtype=float)
        dq = np.array([m.dq for m in msg.motor_state[:27]], dtype=float)
        try:
            quat = vector(msg.imu_state.quaternion, 4, 'IMU quaternion')
            gyro = vector(msg.imu_state.gyroscope, 3, 'IMU gyro')
            accel = vector(msg.imu_state.accelerometer, 3, 'IMU acceleration')
            rpy = vector(msg.imu_state.rpy, 3, 'IMU rpy')
            check_body_target(self.cfg, q)
            vector(dq, 27, 'joint velocities')
            # IMU is on the torso; undo measured waist yaw for pelvis-local up.
            up = Rotation.from_euler('z', q[12]).as_matrix() @ rotation_wxyz(quat).T @ [0, 0, 1]
        except ValueError as error:
            self.state = None
            self.node.get_logger().error(str(error))
            return
        stamp = self.node.get_clock().now().nanoseconds * 1e-9
        self.state = dict(q=q, dq=dq, quat=quat, gyro=gyro, accel=accel, rpy=rpy,
                          up=up, received=time.monotonic())
        # Unitree LowState has no ROS header: this is receipt-time synchronization.
        self.history.append((stamp, q.copy()))

    def on_remote(self, msg):
        try:
            self.operator.packet(msg.wireless_remote, time.monotonic())
        except (ValueError, TypeError) as error:
            self.node.get_logger().error(f'Invalid remote packet: {error}')

    def on_hand(self, msg):
        try:
            if len(msg.states) != 12:
                raise ValueError('Expected exactly 12 Inspire state channels')
            q = vector([s.q for s in msg.states], 12, 'hand positions')
            if np.any((q < 0) | (q > 1)):
                raise ValueError('Inspire state positions are outside [0,1]')
            lost = np.array([s.lost for s in msg.states], dtype=np.int64)
            self.hand_fault = None
        except (ValueError, RuntimeError) as error:
            self.hand_fault = str(error)
            return
        self.hand = (q, lost)

    def synchronized_q(self, stamp):
        if not self.history or stamp < self.history[0][0] or stamp > self.history[-1][0] + self.cfg['sync_tolerance']:
            raise ValueError('Pose timestamp is outside the buffered joint-state interval')
        nearest = min(self.history, key=lambda item: abs(item[0] - stamp))
        if abs(nearest[0] - stamp) > self.cfg['sync_tolerance']:
            raise ValueError('No joint state close enough to the image timestamp')
        return nearest[1]

    def on_pose(self, msg):
        self.vision = None
        self.vision_object = None
        self.vision_arm_reference = None
        matches = [o for o in msg.objects if o.id == self.cfg['object_id']]
        self.auto_prompt_target_present = (len(matches) == 1 and matches[0].trust == matches[0].TRUST_OK
                                           and matches[0].state == 'tracking' and matches[0].held_frames == 0)
        try:
            if msg.header.frame_id != self.cfg['hand_eye']['camera_frame']:
                raise ValueError(f'Camera frame mismatch: {msg.header.frame_id!r}')
            # Convert the camera host's clock to the control computer's clock.
            # Use the corrected image instant for matching robot FK history.
            stamp = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                     + self.cfg.get('camera_stamp_offset_sec', 0.0))
            if len(matches) != 1:
                raise ValueError('Configured object_id is missing or duplicated')
            obj = matches[0]
            if obj.trust != obj.TRUST_OK or obj.state != 'tracking' or obj.held_frames != 0:
                raise ValueError('FoundationPose object is untrusted or carried without a measurement')
            p = obj.pose.pose
            # Compute camera FK at image time, not at the later callback time.
            image_q = self.synchronized_q(stamp)
            hands = None if self.hand is None else self.hand[0]
            pelvis_object = self.kin.camera_object(
                image_q, [p.position.x, p.position.y, p.position.z],
                [p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z],
                hands)
            pelvis_goal = self.kin.grasp_goal(pelvis_object)
            foot_pelvis = np.linalg.inv(self.kin.pelvis_foot(image_q, hands))
            matrix = foot_pelvis @ pelvis_object
            goal = foot_pelvis @ pelvis_goal
            if self.last_visual_goal is not None:
                distance = np.linalg.norm(goal[:3, 3] - self.last_visual_goal[:3, 3])
                angle = Rotation.from_matrix(goal[:3, :3] @ self.last_visual_goal[:3, :3].T).magnitude()
                if distance > 0.10 or angle > np.deg2rad(45):
                    raise ValueError('Object pose jumped >10 cm / 45 deg; reacquisition is required')
            self.last_visual_goal = goal.copy()
            self.vision = (goal, stamp)
            self.vision_object = matrix.copy()
            self.vision_arm_reference = np.asarray(image_q[20:27], dtype=float).copy()
            self.vision_fault = None
        except (ValueError, KeyError) as error:
            self.vision_fault = str(error)

    def spin(self, seconds=0.0):
        end = time.monotonic() + seconds
        while True:
            self.ros.spin_once(self.node, timeout_sec=0.0)
            if time.monotonic() >= end or self.exit_requested:
                return
            time.sleep(min(0.001, max(0, end - time.monotonic())))

    def body_health(self):
        if self.state is None:
            raise RuntimeError('Body feedback missing or invalid')

    def lowcmd_ownership(self):
        count = self.node.count_publishers('/lowcmd')
        publishers = self.node.get_publishers_info_by_topic('/lowcmd')
        names = [p.node_name for p in publishers]
        if count == 0:
            raise DebugNotReady('未检测到 /lowcmd 发布者，请先启动 H1_2_bridge。publisher count=0')
        if count != 1 or names != ['robot_bridge']:
            raise DebugNotReady(
                '未确认进入 debug 模式，或仍有其他底层控制程序占用 /lowcmd。'
                f'publisher count={count}，发布者={names}。'
                '请先在遥控器按 L2 + R2 进入 debug 模式，并确认只剩 robot_bridge 发布者；'
                '当前拒绝启动或继续 policy 控制。')

    def log(self, message, level='info'):
        node = getattr(self, 'node', None)
        logger = node.get_logger() if hasattr(node, 'get_logger') else None
        if logger is None:
            print(message, flush=True)
        elif level == 'info':
            logger.info(message)
        elif level in ('warn', 'warning'):
            logger.warning(message)
        elif level == 'error':
            logger.error(message)
        else:
            raise ValueError(f'Unknown log level: {level}')

    def print_summary(self):
        print('\n========== H1_2 Grasp Deploy ==========')
        print('robot_type:       H1_2')
        print('num_dof:          27')
        print('actor_action_dim: 12')
        print('policy_dt:        0.02')
        print(f'remote_topic:     {self.cfg["remote_topic"]}')
        print('walk command:     [0. 0. 0.]')
        print(f'arm PD: shoulder/elbow={self.cfg["arm_pd"]["shoulder_elbow"]}, '
              f'wrist={self.cfg["arm_pd"]["wrist"]}')
        print('action joints:')
        for i, name in enumerate(JOINT_NAMES[:12]):
            print(f'  {i:02d}: {name}')
        print('\nController bindings:')
        print('  L2 + START  : start robot control/default posture; policy stays OFF')
        print('  L1 + R1 + A : init deploy in STILL mode')
        print('  A           : enable/disable joystick walking (center sticks first)')
        print('  X           : toggle right arm grasp on/off (left stays nominal)')
        print('  Hold L2 + Y : teach both arms (gravity + damping); release to hold')
        print('  Y           : enter/exit hand-eye arm mode; entering holds position')
        print('  Up / Down   : next / previous calibration waypoint')
        print('  Left stick  : translation, linear mapping, max 0.3 m/s total')
        print('  Right stick : yaw velocity')
        print('  B           : reset to walking-off, reaching-off')
        print('  L1 + Up + A : stop robot control')
        print('  L2+Up+Left  : bridge/client stop combination')
        print('================================================\n', flush=True)

    def debug_ready(self, now):
        try:
            self.lowcmd_ownership()
        except DebugNotReady as error:
            if not getattr(self, '_debug_waiting', False):
                # Loss of ownership invalidates all enables; never replay waiting keys.
                try:
                    self.stop_body()
                except RuntimeError as stop_error:
                    self._stop_unconfirmed = True
                    self.log(f'BODY STOP NOT CONFIRMED: {stop_error}', 'error')
                self._debug_waiting = True
            self.operator.events.clear()
            message = str(error)
            if (message != getattr(self, '_debug_last_message', None)
                    or now-getattr(self, '_debug_last_log', -float('inf')) >= 2.0):
                self.log(message + ' 脚本保持运行，等待 debug 条件满足。', 'error')
                self._debug_last_log, self._debug_last_message = now, message
            return False
        if getattr(self, '_debug_waiting', False):
            if getattr(self, '_stop_unconfirmed', False):
                try:
                    self.stop_body()
                except RuntimeError as stop_error:
                    if now-getattr(self, '_debug_last_log', -float('inf')) >= 2.0:
                        self.log(f'BODY STOP NOT CONFIRMED: {stop_error}', 'error')
                        self._debug_last_log = now
                    return False
                self._stop_unconfirmed = False
            self._debug_waiting = False
            self.operator.reset()
            self.operator.stop_pending = False
            self.log('debug 接管条件已满足，继续等待 L2 + START；policy 未启用。')
        return True

    def hand_health(self):
        if self.hand_fault:
            raise RuntimeError(self.hand_fault)
        if self.hand is None:
            raise RuntimeError('Need at least one valid 12-channel hand feedback message')

    def visual_goal(self):
        if self.vision is None:
            raise RuntimeError(self.vision_fault or 'No object pose')
        goal, _ = self.vision
        return goal.copy()

    def preflight(self):
        deadline = time.monotonic() + self.cfg['startup_timeout']
        error = 'No body feedback'
        while not self.exit_requested:
            self.spin(0.02)
            self.report_selector_startup()
            if not self.debug_ready(time.monotonic()):
                deadline = time.monotonic()+self.cfg['startup_timeout']
                continue
            try:
                self.body_health()
                if time.monotonic() - self.operator.received >= 0.5:
                    raise RuntimeError(f'No fresh remote packets on {self.cfg["remote_topic"]}')
                body = self.controller.body
                if not body.start_control_client.service_is_ready() or not body.stop_control_client.service_is_ready():
                    raise RuntimeError('Bridge start/stop service is unavailable')
                if self.node.count_subscribers('/robot_cmd') < 1:
                    raise RuntimeError('No bridge subscriber on /robot_cmd')
                if self.node.count_publishers('/robot_cmd') != 1:
                    raise RuntimeError('Another body command publisher is active')
                return
            except RuntimeError as exc:
                error = str(exc)
                if time.monotonic() >= deadline:
                    self.log(error + ' Waiting for ROS interfaces/feedback...', 'warn')
                    deadline = time.monotonic()+self.cfg['startup_timeout']

    def report_selector_startup(self):
        pool = getattr(self, 'selector_pool', None)
        if pool is None or getattr(self, 'selector_future', None) is not None or not hasattr(pool, 'poll_startup'):
            return
        state, detail = pool.poll_startup()
        report = (state, detail)
        if state in ('ready', 'error') and report != getattr(self, 'selector_startup_reported', None):
            self.selector_startup_reported = report
            if state == 'ready':
                self.log('[grasp] MuJoCo IK selector initialized and warmed.')
            else:
                self.log(f'[grasp] MuJoCo IK selector initialization failed: {detail}', 'error')

    def service(self, client, request):
        future = client.call_async(request)
        deadline = time.monotonic() + self.cfg['service_timeout']
        while not future.done() and time.monotonic() < deadline:
            self.spin(0.005)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError('Control service timed out; actual bridge state is unknown')
        result = future.result()
        if result is None or not result.success:
            raise RuntimeError(f'Control service rejected request: {result}')
        return result

    def transition(self, stage):
        self.stage, self.stage_started = stage, time.monotonic()
        if self.q_command is not None:
            self.arm_goal = self.q_command[20:].copy()
        if stage in ('OPEN', 'OBSERVE_PREPARE', 'MOVE_TO_OBSERVE', 'OBSERVE', 'SELECT_GRASP', 'SELECT_HAND_PREPARE', 'PREGRASP', 'DESCEND', 'WAIT_BEFORE_CLOSE', 'CLOSE', 'LIFT', 'HOLD', 'FAULT_HOLD'):
            self.log(f'[grasp] stage={stage}')

    def arm_hold(self, reason):
        self.q_command[12:] = self.state['q'][12:]
        if hasattr(self, 'operator'):
            self.operator.grasp_enabled = False
        self.transition('FAULT_HOLD')
        self.log(f'Grasp suspended; standing continues, hand publication stops: {reason}', 'error')

    def grasp_tick(self, now, dt):
        elapsed = now - self.stage_started
        if self.stage == 'STAND':
            return
        if self.stage == 'RETURN_DEFAULT':
            self.q_command[12:] = bounded_step(self.q_command[12:], self.cfg['default_q'][12:],
                                               self.cfg['max_arm_speed'], dt)
            if np.max(np.abs(self.q_command[12:] - self.cfg['default_q'][12:])) < 1e-3:
                self.transition('STAND')
            return
        if self.stand_only or self.stage == 'FAULT_HOLD':
            return
        self.hand_health()
        closed = self.stage in ('CLOSE', 'LIFT', 'HOLD')
        selected = getattr(self, 'selected_closed' if closed else 'selected_open', None)
        wanted = (selected if selected is not None else self.cfg['right_closed' if closed else 'right_open']).copy()
        if self.stage in ('OPEN', 'OBSERVE_PREPARE', 'MOVE_TO_OBSERVE', 'OBSERVE', 'SELECT_GRASP'):
            wanted[4:6] = 1.0  # fully open thumb bend and rotation during observation
        elif self.stage in ('SELECT_HAND_PREPARE', 'PREGRASP', 'DESCEND', 'WAIT_BEFORE_CLOSE'):
            # Keep thumb bend fully open through descent and the pre-close
            # pause. Apply the selected closing target only in CLOSE.
            wanted[4] = 1.0  # retain the grasp-specific thumb rotation
        self.hand_command[:6] = bounded_step(self.hand_command[:6], wanted,
                                             self.cfg['max_hand_speed'], dt)
        if now - self.last_hand_publish >= 0.05:
            self.controller.send_hand_cmd(left=self.hand_command[6:].tolist(), right=self.hand_command[:6].tolist())
            self.last_hand_publish = now
        if self.stage == 'OPEN':
            # Advance once the commanded ramp reaches its target. This does not
            # confirm that the physical fingers have reached the target.
            if np.max(np.abs(self.hand_command[:6] - wanted)) < 1e-4:
                self.observation_prepare_goal = self.q_command[20:].copy()
                for name, value in self.cfg['observation_prepare_arm'].items():
                    self.observation_prepare_goal[JOINT_NAMES.index(name) - 20] = float(value)
                self.transition('OBSERVE_PREPARE')
            return
        if self.stage == 'OBSERVE_PREPARE':
            self.q_command[20:] = bounded_step(self.q_command[20:], self.observation_prepare_goal,
                                               self.cfg['max_arm_speed'], dt)
            if np.max(np.abs(self.q_command[20:] - self.observation_prepare_goal)) < 1e-4:
                self.observation_goal = self.kin.observation_wrist_goal(self.state['q'], self.hand[0])
                self.transition('MOVE_TO_OBSERVE')
            return
        if self.stage == 'OBSERVE':
            # Camera visibility can require the initial arm posture. Keep standing
            # while waiting; never substitute a simulated or untrusted object pose.
            try:
                goal = self.visual_goal()
            except RuntimeError as error:
                auto = getattr(self, 'auto_prompt', None)
                if auto is not None:
                    camera = self.kin.camera_object(self.state['q'], [0., 0., 0.],
                                                    [1., 0., 0., 0.], self.hand[0])
                    auto.tick(camera[:3, :3].T @ self.state['up'],
                              getattr(self, 'auto_prompt_target_present', False))
                reason = str(error)
                if (reason != getattr(self, 'observe_warning_reason', None)
                        or now - getattr(self, 'observe_warning_at', float('-inf')) >= 5.0):
                    self.log(f'[grasp] OBSERVE waiting for valid object pose: {reason}', 'warn')
                    self.observe_warning_at = now
                    self.observe_warning_reason = reason
                return
            if self.vision_object is None:
                raise RuntimeError('No validated object pose for grasp selection')
            previous = getattr(self, 'selector_future', None)
            if previous is not None and not previous.done():
                raise RuntimeError('Previous grasp selection is still running')
            try:
                if self.selector_pool is None:
                    self.selector_pool = SelectorPool()
                self.selector_pelvis_foot = self.kin.pelvis_foot(self.state['q'], self.hand[0])
                self.execution_up = self.state['up'].copy()
                observed = getattr(self, 'vision_arm_reference', None)
                self.grasp_posture_reference = (
                    self.state['q'][20:27].copy() if observed is None else observed.copy())
                self.log('[grasp] observation posture reference_rad='
                         + np.array2string(self.grasp_posture_reference, precision=4))
                # The service already owns select_grasp. Importing it here
                # loads IK/SciPy dependencies inside the motor control cycle.
                self.selector_future = self.selector_pool.submit(None, self.state['q'].copy(),
                    self.hand[0].copy(), self.selector_pelvis_foot @ self.vision_object, self.state['up'].copy(),
                    self.cfg.get('grasp_height_offset_m', 0.0), self.grasp_posture_reference.copy(),
                    self.cfg.get('grasp_object_offset_m', [0., 0., 0.]))
            except (ImportError, OSError, RuntimeError) as error:
                raise RuntimeError(f'Could not start grasp selector: {error}') from error
            quat = Rotation.from_matrix(self.vision_object[:3, :3]).as_quat()
            self.log(f"[FoundationPose] frame=right_ankle_roll_link id={self.cfg['object_id']} "
                     f'position_m={np.array2string(self.vision_object[:3, 3], precision=4)} '
                     f'quaternion_wxyz={np.array2string(quat[[3, 0, 1, 2]], precision=5)}')
            self.transition('SELECT_GRASP')
            return
        if self.stage == 'SELECT_GRASP':
            if not self.selector_future.done():
                return
            try:
                result = self.selector_future.result()
                self.selector_future = None
                goal = np.asarray(result['goal'], dtype=float)
                opened = np.asarray(result['open'], dtype=float)
                closed = np.asarray(result['closed'], dtype=float)
                if (goal.shape != (4, 4) or opened.shape != (6,) or closed.shape != (6,)
                        or not np.isfinite(np.r_[goal.ravel(), opened, closed]).all()
                        or np.any((opened < 0) | (opened > 1)) or np.any((closed < 0) | (closed > 1))):
                    raise ValueError('Invalid grasp selector output')
            except Exception as error:
                raise RuntimeError(f'Grasp selection failed: {error}') from error
            if self.selector_pelvis_foot is None:
                raise RuntimeError('Missing right-foot frame for grasp selection')
            self.locked_grasp_goal = np.linalg.inv(self.selector_pelvis_foot) @ goal
            self.execution_grasp_goal = goal.copy()
            self.selected_open, self.selected_closed = opened.copy(), closed.copy()
            self.log(f"[grasp] selected {result['template']} symmetry={result['symmetry_deg']} (Jacobian IK + posture nullspace; joint limits only)")
            self.transition('SELECT_HAND_PREPARE')
            return
        if self.stage == 'SELECT_HAND_PREPARE':
            # Like OPEN, this checks the command ramp, not physical finger arrival.
            if np.max(np.abs(self.hand_command[:6] - wanted)) < 1e-4:
                self.transition('PREGRASP')
            return
        if self.stage == 'WAIT_BEFORE_CLOSE':
            if elapsed >= self.cfg['pre_close_wait_seconds']:
                self.transition('CLOSE')
            return
        if self.stage == 'CLOSE':
            if (elapsed >= self.cfg['close_seconds']
                    and np.max(np.abs(self.hand_command[:6] - wanted)) < 1e-4):
                # No force/contact sensor is exposed here: lift is an attempted grasp.
                self.kin.update(self.state['q'], self.hand[0])
                self.frozen_goal = self.kin.measured_wrist()
                self.frozen_goal[:3, 3] += self.execution_up * self.cfg['lift_height']
                self.transition('LIFT')
            return
        if self.stage == 'HOLD':
            return
        if self.stage == 'MOVE_TO_OBSERVE':
            goal = self.observation_goal.copy()
        elif self.stage in ('PREGRASP', 'DESCEND'):
            if self.locked_grasp_goal is None or self.execution_grasp_goal is None:
                raise RuntimeError('No locked grasp goal; observe the object again')
            goal = self.execution_grasp_goal.copy()
            clearance = self.cfg['pregrasp_clearance']
            if self.stage == 'DESCEND':
                clearance *= max(0.0, 1 - elapsed / self.cfg['descent_seconds'])
            goal[:3, 3] += self.execution_up * clearance
        else:
            goal = self.frozen_goal.copy()
        self.kin.update(self.state['q'], self.hand[0])
        wrist = self.kin.measured_wrist()
        dp = np.linalg.norm(wrist[:3, 3] - goal[:3, 3])
        dr = Rotation.from_matrix(goal[:3, :3] @ wrist[:3, :3].T).magnitude()
        self._ik_error, self._ik_rotation_deg = float(dp), float(np.rad2deg(dr))
        tolerance_scale = 4.0 if self.stage == 'PREGRASP' else 2.0 if self.stage == 'MOVE_TO_OBSERVE' else 1.0
        rotation_tolerance_scale = 2.0 if self.stage in ('PREGRASP', 'MOVE_TO_OBSERVE') else 1.0
        reached = (dp < self.cfg['position_tolerance'] * tolerance_scale
                   and dr < np.deg2rad(self.cfg['rotation_tolerance_deg'] * rotation_tolerance_scale))
        if (self.stage == 'MOVE_TO_OBSERVE' and not reached and elapsed >= 2.
                and now - getattr(self, '_observe_progress_at', float('-inf')) >= 2.):
            self._observe_progress_at = now
            tracking = float(np.max(np.abs(self.q_command[20:] - self.state['q'][20:])))
            pending = self.future is not None and not self.future.done()
            meta = getattr(self, 'future_meta', None)
            age = max(0., now - meta[0]) if pending and meta is not None else 0.
            worker = getattr(self, 'worker_kin', None)
            step_error = getattr(getattr(worker, 'ik', None), 'last_step_error', None)
            self.log(
                f'[grasp] MOVE_TO_OBSERVE waiting: elapsed_s={elapsed:.1f}, '
                f'position_error_m={dp:.4f}/{self.cfg["position_tolerance"] * tolerance_scale:.4f}, '
                f'rotation_error_deg={np.degrees(dr):.2f}/{self.cfg["rotation_tolerance_deg"] * rotation_tolerance_scale:.2f}, '
                f'max_joint_tracking_error_rad={tracking:.4f}, '
                f'ik_pending={pending}, pending_s={age:.3f}, '
                f'model_step_weighted_error={step_error}, '
                f'target_xyz_pelvis_m={np.array2string(goal[:3, 3], precision=4)}, '
                f'measured_xyz_pelvis_m={np.array2string(wrist[:3, 3], precision=4)}'
            )
        if reached and (self.stage != 'DESCEND' or elapsed >= self.cfg['descent_seconds']):
            self.q_command[20:] = self.state['q'][20:]
            # Preserve an outstanding future until consumed so no jobs accumulate.
            if self.stage == 'MOVE_TO_OBSERVE':
                # Use an image measured after reaching the observation pose,
                # rather than the last valid frame acquired while moving.
                self.vision = None
                self.last_visual_goal = None
                auto = getattr(self, 'auto_prompt', None)
                if auto is not None:
                    auto.begin()
            self.transition({'MOVE_TO_OBSERVE': 'OBSERVE', 'PREGRASP': 'DESCEND', 'DESCEND': 'WAIT_BEFORE_CLOSE', 'LIFT': 'HOLD'}[self.stage])
            if self.stage == 'HOLD':
                print('Lift sequence finished. Grip is UNVERIFIED; standing/holding continues until Ctrl+C.', flush=True)
            return
        if self.future is not None and self.future.done():
            _, stage = self.future_meta
            result = self.future.result()
            self.future = None
            if stage == self.stage:
                self.arm_goal = result
        if self.future is None and now - self.last_ik >= 1 / self.cfg['ik_hz']:
            self.future = self.pool.submit(self.worker_kin.incremental, self.state['q'].copy(), goal,
                                           self.hand[0].copy(),
                                           getattr(self, 'grasp_posture_reference', None))
            self.future_meta = (now, self.stage)
            self.last_ik = now
        self.q_command[20:] = bounded_step(self.q_command[20:], self.arm_goal,
                                          self.cfg['max_arm_speed'], dt)

    def start_body(self):
        from bridge_interface.srv import SetDefaultPosition
        self.body_health()
        self.lowcmd_ownership()
        if self.node.count_publishers('/robot_cmd') != 1:
            raise RuntimeError('Another body command publisher is active')
        request = SetDefaultPosition.Request()
        # Same reference sequence: L2+START requests the bound full default,
        # bridge performs its own transition. No policy or client motor stream yet.
        request.default_position = self.cfg['default_q'].tolist()
        request.default_kp = self.cfg['kp'].tolist()
        request.default_kd = self.cfg['kd'].tolist()
        self.start_attempted, self.stop_attempted = True, False
        self.operator.phase = 'DEFAULT_TRANSITION'
        self.default_started = time.monotonic()
        self.log('Starting control...')
        self.service(self.controller.body.start_control_client, request)
        self.q_command = self.cfg['default_q'].copy()
        self.policy.reset()
        self.transition('DEFAULT_TRANSITION')

    def stop_body(self):
        self.reset_selector()
        from std_srvs.srv import Trigger
        self.operator.reset()
        self.teach_active = False
        self.calibration_active = False
        self.calibration_goal = None
        self.operator.stop_pending = False
        self.policy.reset()
        self.transition('WAIT_START')
        if self.start_attempted and not self.stop_attempted:
            response = self.service(self.controller.body.stop_control_client, Trigger.Request())
            self.stop_attempted = True
            self.log('Stopped robot control.')

    def reset_selector(self):
        future = getattr(self, 'selector_future', None)
        if future is not None:
            future.cancel()
        self.selector_future = None
        self.selector_pelvis_foot = None

    def cancel_grasp(self):
        self.operator.grasp_enabled = False
        self.reset_selector()
        self.selected_open = self.selected_closed = None
        self.locked_grasp_goal = None
        self.execution_grasp_goal = None
        self.execution_up = None
        self.last_visual_goal = None
        self.grasp_posture_reference = None
        self.vision_arm_reference = None
        self.vision = None
        self.transition('RETURN_DEFAULT')

    def begin_grasp(self):
        from grasp_core import calibration
        self.reset_selector()
        if self.stand_only:
            raise RuntimeError('Grasp is disabled by --stand-only')
        calibration(self.cfg)
        self.hand_health()
        if not self.vision_available or self.node.count_publishers(self.cfg['pose_topic']) == 0:
            raise RuntimeError('FoundationPose publisher/messages are unavailable')
        if (self.node.count_subscribers('/inspire/cmd') == 0
                or self.node.count_publishers('/inspire/cmd') != 1):
            raise RuntimeError('Missing Inspire driver or competing hand command publisher')
        if self.selector_pool is None:
            self.selector_pool = SelectorPool()
        self.selector_pool.start()
        self.hand_command = self.hand[0].copy()
        self.selected_open = self.selected_closed = None
        self.locked_grasp_goal = None
        self.execution_grasp_goal = None
        self.execution_up = None
        self.last_visual_goal = None
        self.grasp_posture_reference = None
        self.vision_arm_reference = None
        self.vision = None
        self.operator.grasp_enabled = True
        self.transition('OPEN')

    def calibration_exit(self, reason):
        self.calibration_active = False
        self.calibration_goal = None
        if (self.state is not None and self.q_command is not None
                and time.monotonic() - self.state['received'] <= 0.25):
            self.q_command[20:] = self.state['q'][20:].copy()
        self.operator.move_enabled = False
        self.operator.joystick_ready = False
        self.log(f'Hand-eye mode stopped; holding arm (latest safe reference): {reason}')

    def calibration_enter(self, now):
        if self.operator.grasp_enabled or self.stage != 'STAND':
            raise RuntimeError('Cancel grasp and wait for STAND before hand-eye mode')
        if self.state is None or now - self.state['received'] > 0.25:
            raise RuntimeError('Need fresh body feedback before hand-eye mode')
        names, points = load_waypoints(self.cfg['calibration_waypoints'], self.cfg['lower'], self.cfg['upper'])
        self.calibration_names, self.calibration_points = names, points
        self.calibration_index, self.calibration_goal = -1, None
        self.q_command[20:] = self.state['q'][20:].copy()
        self.operator.move_enabled = self.operator.joystick_ready = False
        self.calibration_active = True
        self.log(f'Hand-eye mode: holding current arm; {len(names)} candidate points loaded. Up selects P01; check workspace first.')

    def calibration_select(self, direction, now):
        if now - self.operator.received >= 0.5 or self.state is None or now - self.state['received'] > 0.25:
            raise RuntimeError('Remote or body feedback is stale')
        index = self.calibration_index + direction
        if not 0 <= index < len(self.calibration_names):
            raise RuntimeError('No waypoint in that direction')
        self.calibration_index = index
        self.calibration_goal = self.calibration_points[index].copy()
        self.log(f'Hand-eye target {self.calibration_names[index]}: {self.calibration_goal.round(3).tolist()} rad')

    def operator_tick(self, now):
        if self.operator.stop_pending:
            self.stop_body()
            return
        if not self.debug_ready(now):
            return
        if self.operator.phase == 'DEFAULT_TRANSITION':
            elapsed = now-self.default_started
            # Reference RobotClient.update_robot_state() is a time gate only.
            # No added posture-convergence condition or 30-second exit branch.
            if elapsed > self.cfg['bridge_duration']:
                self.operator.phase = 'WAIT_POLICY'
                self.transition('WAIT_POLICY')
        while self.operator.events:
            event, received = self.operator.events.popleft()
            if now-received >= 0.5:
                continue
            if getattr(self, 'teach_active', False):
                continue  # Stop is handled above; ignore all other events while teaching.
            if event == 'START' and self.operator.phase in ('WAIT_START', 'DEFAULT_TRANSITION'):
                self.start_body()
            elif event == 'ENABLE_POLICY':
                was_running = self.operator.phase == 'POLICY'
                if self.operator.enable_policy():
                    self.calibration_active = False
                    self.calibration_goal = None
                    self.policy.reset()
                    if was_running:
                        self.cancel_grasp()
                    else:
                        self.q_command = self.cfg['default_q'].copy()
                        self.transition('STAND')
                    self.log('Initialized H1_2 deploy in STILL mode.')
                else:
                    self.log('Start robot control before enabling deploy.', 'warn')
            elif event in ('READY_POSITION', 'ZERO_POSITION'):
                if self.operator.phase in ('WAIT_START', 'DEFAULT_TRANSITION'):
                    from std_srvs.srv import Trigger
                    ready = event == 'READY_POSITION'
                    self.log('Ready position control...' if ready else 'Zero position control...')
                    client = (self.controller.body.ready_position_client if ready
                              else self.controller.body.goto_zero_position_client)
                    self.start_attempted, self.stop_attempted = True, False
                    self.service(client, Trigger.Request())
                    self.operator.reset()
                    self.policy.reset()
                    self.transition('WAIT_START')
                else:
                    self.log('Control already started, please stop the control first.', 'warn')
            elif self.operator.phase == 'POLICY':
                if event == 'TOGGLE_CALIBRATION':
                    if getattr(self, 'calibration_active', False):
                        self.calibration_exit('Y pressed')
                    else:
                        try:
                            self.calibration_enter(now)
                        except (RuntimeError, ValueError, OSError) as error:
                            self.log(f'Hand-eye mode not enabled: {error}', 'warn')
                elif event in ('CALIBRATION_NEXT', 'CALIBRATION_PREVIOUS'):
                    if getattr(self, 'calibration_active', False):
                        try:
                            self.calibration_select(1 if event == 'CALIBRATION_NEXT' else -1, now)
                        except RuntimeError as error:
                            self.log(f'Hand-eye point not selected: {error}', 'warn')
                elif event == 'TOGGLE_MOVE' and getattr(self, 'calibration_active', False):
                    self.log('Walking disabled in hand-eye mode.', 'warn')
                elif event == 'TOGGLE_GRASP' and getattr(self, 'calibration_active', False):
                    self.log('Grasp disabled in hand-eye mode.', 'warn')
                elif event == 'TOGGLE_MOVE':
                    self.operator.move_enabled = not self.operator.move_enabled
                    self.operator.joystick_ready = False
                    self.log(f'[teleop] move_enabled={self.operator.move_enabled}')
                elif event == 'TOGGLE_GRASP':
                    if self.operator.grasp_enabled:
                        self.cancel_grasp()
                    else:
                        try:
                            self.begin_grasp()
                        except (RuntimeError, ValueError) as error:
                            self.log(f'Grasp not enabled: {error}', 'warn')
                    self.log(f'[teleop] right_arm_reaching_active={self.operator.grasp_enabled}')
                elif event == 'RESET' and getattr(self, 'calibration_active', False):
                    self.calibration_exit('B pressed')
                elif event == 'RESET':
                    self.operator.move_enabled = self.operator.joystick_ready = False
                    self.cancel_grasp()
                    self.log('[teleop] reset command')

    def update_teach_mode(self, now):
        """Return whether arms must stay compliant; never resume PD from stale state."""
        held = (self.operator.teach_held and now - self.operator.received < 0.5)
        fresh = self.state is not None and now - self.state.get('received', -float('inf')) <= 0.25
        if getattr(self, 'teach_active', False):
            if not held and fresh:
                self.q_command[13:27] = self.state['q'][13:27].copy()
                self.teach_active = False
                self.teach_stale_warned = False
                self.operator.teach_needs_release = True
                self.operator.events.clear()
                self.log('Teach OFF: PD holding current measured arm positions.')
                return False
            if not fresh and not self.teach_stale_warned:
                self.log('Teach feedback stale: keeping arm Kp zero; waiting for fresh state before PD hold.', 'error')
                self.teach_stale_warned = True
            if fresh:
                self.q_command[13:27] = self.state['q'][13:27].copy()
                self.teach_stale_warned = False
            return True
        ready = (held and self.operator.teach_since is not None
                 and now - self.operator.teach_since >= 0.5
                 and not self.operator.teach_needs_release)
        if not ready:
            return False
        if self.stage != 'STAND' or self.operator.grasp_enabled or not fresh:
            self.operator.teach_needs_release = True
            self.log('Teach not enabled: require STAND, no grasp, and fresh body feedback.', 'warn')
            return False
        if np.any(np.asarray(self.cfg['kd'])[13:27] <= 0):
            self.operator.teach_needs_release = True
            self.log('Teach not enabled: all arm damping gains must be positive.', 'error')
            return False
        self.teach_active = True
        self.calibration_goal = None
        self.operator.move_enabled = self.operator.joystick_ready = False
        self.operator.events.clear()
        self.q_command[13:27] = self.state['q'][13:27].copy()
        self.log('Teach ON: both arms Kp=0, damping and gravity compensation; release L2+Y to hold.')
        return True

    def control_tick(self, now, dt):
        """The single guarded policy + motor publication path."""
        if self.exit_requested:
            return
        self.operator_tick(now)
        if self.operator.phase != 'POLICY' or self.operator.stop_pending or self.exit_requested:
            return
        if self.node.count_publishers('/robot_cmd') != 1:
            raise RuntimeError('Another body command publisher appeared')
        if self.operator.grasp_enabled and self.node.count_publishers('/inspire/cmd') != 1:
            raise RuntimeError('Another hand command publisher appeared')
        teaching = self.update_teach_mode(now)
        if not teaching and getattr(self, 'calibration_active', False) and (
                now - self.operator.received >= 0.5 or self.state is None or
                now - self.state['received'] > 0.25):
            self.calibration_exit('remote or body feedback stale')
        if (not teaching and getattr(self, 'calibration_active', False) and
                np.max(np.abs(self.q_command[20:] - self.state['q'][20:])) > 0.20):
            self.calibration_exit('right-arm tracking error exceeds 0.20 rad')
        command = self.operator.command(now)
        self.q_command[:12] = self.policy.step(
            self.state['q'], self.state['dq'], self.state['quat'], self.state['gyro'],
            self.state['accel'], command, reaching_active=self.operator.grasp_enabled)
        try:
            if teaching:
                pass
            elif getattr(self, 'calibration_active', False):
                if self.calibration_goal is not None:
                    self.q_command[20:] = bounded_step(self.q_command[20:], self.calibration_goal,
                                                      0.10, min(max(dt, 0.0), 0.02))
            else:
                self.grasp_tick(now, dt)
        except (RuntimeError, ValueError) as error:
            self.arm_hold(error)
        check_body_target(self.cfg, self.q_command)
        self.kin.update(self.state['q'], None if self.hand is None else self.hand[0])
        self.kin.model.opt.gravity[:] = -9.81 * self.state['up']
        tau = self.kin.gravity_torque()
        kp = self.cfg['kp']
        if teaching:
            kp = kp.copy()
            kp[13:27] = 0.0
            if now - self.state['received'] > 0.25:
                # Do not apply a gravity estimate computed from stale feedback.
                tau[13:27] = 0.0
        if self.operator.stop_pending or self.exit_requested:
            return
        body = self.controller.body
        body.cmd.hold_position = False
        body.cmd.duration = 1 / self.cfg['control_hz']
        body.send_cmd(self.q_command, target_tau=tau, target_kp=kp, target_kd=self.cfg['kd'])

    def run(self):
        self.policy.reset()
        # Discard keys accumulated during preflight: require a fresh operator action.
        self.operator.reset()
        self.transition('WAIT_START')
        previous = time.monotonic()
        deadline = previous
        while not self.exit_requested:
            self.spin()
            self.report_selector_startup()
            now = time.monotonic()
            dt, previous = now - previous, now
            try:
                if self.operator.phase == 'POLICY':
                    self.body_health()
                self.control_tick(now, dt)
            except DebugNotReady:
                # Ownership can change between the periodic gate and START itself.
                self.debug_ready(time.monotonic())
            deadline += 1 / self.cfg['control_hz']
            # A delayed cycle never produces a burst of catch-up policy updates.
            if deadline < time.monotonic():
                deadline = time.monotonic() + 1 / self.cfg['control_hz']
            self.spin(max(0, deadline - time.monotonic()))

    def close(self):
        try:
            self.stop_body()
        except Exception as error:
            print(f'BODY STOP NOT CONFIRMED: {error}', file=sys.stderr, flush=True)
        if self.auto_prompt is not None:
            self.auto_prompt.close()
        if self.selector_pool is not None:
            self.selector_pool.close()
        self.pool.shutdown(wait=False, cancel_futures=True)
        self.node.destroy_node()
        self.ros.shutdown()


def main():
    args = arguments()
    sys.path.insert(0, str(args.sim_root.resolve() / 'src'))
    # Lazy imports keep --help independent of ROS/model installation.
    global np, Rotation, Kinematics, JOINT_NAMES, vector, rotation_wxyz
    global check_body_target, bounded_step
    import numpy as np
    from scipy.spatial.transform import Rotation
    from grasp_core import (Kinematics, JOINT_NAMES, vector, rotation_wxyz, check_body_target,
                            bounded_step, calibration, load_settings, make_policy)
    cfg = load_settings(args.config, args.sim_root)
    cfg['calibration_waypoints'] = str(args.sim_root.resolve() / 'config/calibration/hand_eye_waypoints_sim.json')
    policy, kin = make_policy(cfg), Kinematics(cfg)
    q = cfg['default_q'].copy()
    if not args.execute and not args.preflight:
        samples = []
        for _ in range(25):
            start = time.perf_counter()
            check_body_target(cfg, np.r_[policy.step(q, np.zeros(27), [1, 0, 0, 0], [0, 0, 0],
                                                   [0, 0, 9.81], [0, 0, 0]), q[12:]])
            samples.append(time.perf_counter() - start)
        print(f'Offline inference: 339 -> 12, 50 Hz; max {max(samples)*1000:.2f} ms; '
              f'provider={policy.session.get_providers()}', flush=True)
        if max(samples) >= 1 / cfg['control_hz']:
            raise RuntimeError('Offline inference exceeded the 20 ms policy budget')
    policy.reset()
    kin.update(q)
    if not args.execute and not args.preflight:
        print(f'Joint order matches bridge; kinematic model nq={kin.model.nq}; grasp={kin.pose.name}', flush=True)
        try:
            calibration(cfg)
            print('Hand-eye configuration is filled (physical accuracy is not certified).', flush=True)
        except ValueError as error:
            print(str(error), flush=True)
        print('Offline check complete. ROS was not initialized; no commands sent.', flush=True)
        return
    import rclpy
    rclpy.init(args=[])
    deployment = None
    try:
        deployment = Deployment(cfg, policy, args.stand_only)
        if args.execute and not args.stand_only:
            deployment.selector_pool = SelectorPool()
            deployment.selector_pool.start()
            deployment.log('[grasp] Initializing MuJoCo IK selector in background.')
        deployment.print_summary()
        signal.signal(signal.SIGINT, lambda *_: setattr(deployment, 'exit_requested', True))
        signal.signal(signal.SIGTERM, lambda *_: setattr(deployment, 'exit_requested', True))
        deployment.preflight()
        if args.execute and not deployment.exit_requested:
            deployment.run()
    finally:
        if deployment is not None:
            deployment.close()
        elif rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, ValueError, ImportError, FileNotFoundError) as error:
        print(f'ERROR: {error}', file=sys.stderr)
        sys.exit(1)

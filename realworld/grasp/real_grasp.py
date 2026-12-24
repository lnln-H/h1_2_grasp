#!/usr/bin/env python3
"""H1-2: 50 Hz standing interface + the common FoundationPose/IK grasp controller.

Default --check is entirely offline. --preflight subscribes only.
Only --execute calls control services or publishes actuator commands.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import signal
import sys
import time

HERE = Path(__file__).resolve().parent
from operator_control import DIRECTION_STEPS, OperatorControl
from calibration_motion import load_waypoints
from cartesian_torque import fresh_additional_torque


class DebugNotReady(RuntimeError):
    """Recoverable ownership condition: print and wait instead of exiting."""


class GraspTaskFailed(RuntimeError):
    """A declared task/IK failure, distinct from an unexpected cycle exception."""


def argument_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=HERE / 'config.yaml')
    parser.add_argument('--task-dir', type=Path, help='Task directory containing task.yaml')
    parser.add_argument('--sim-root', type=Path, default=HERE.parents[1])
    parser.add_argument('--policy', default='', help='Policy iteration number or ONNX path; matching YAML must have the same name')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--check', action='store_true', help='Offline imports, model and inference check (default)')
    group.add_argument('--preflight', action='store_true', help='Read-only ROS readiness check; no commands')
    group.add_argument('--execute', action='store_true', help='Listen for manual startup keys; never auto-start control')
    parser.add_argument('--stand-only', action='store_true', help='Disable grasp; keep manual policy/teleop controls')
    parser.add_argument('--ik-method', choices=('solve_then_interpolate', 'cartesian_interpolate', 'foot_cartesian', 'incremental'),
                        help='Select shared arm interpolation at startup; otherwise use the profile')
    return parser


def arguments():
    return argument_parser().parse_args()


def vision_wait_reason(command, prompt, pose_fault):
    """Describe the current gate without changing any task decision."""
    diagnostic = command.vision_diagnostics or {}
    task_pose = diagnostic.get('task_pose', {})
    if not command.request_image:
        return '共同任务尚未请求视觉：等待观察位命令完成或观察延时'
    if prompt is not None:
        if getattr(prompt, 'reuse_after_registration', False):
            return getattr(prompt, 'box_status', '等待清除SAM2记忆并重新初始化位姿')
        if getattr(prompt, 'add_future', None) is not None:
            return '等待识别端完成物体模型注册'
        if not getattr(prompt, 'registered', False):
            return '物体尚未注册：等待注册服务或查看注册失败日志'
        if getattr(prompt, 'prompt_future', None) is not None:
            return '等待识别端处理本轮框选'
        if not getattr(prompt, 'prompted', False):
            return getattr(prompt, 'box_status', '等待笔记本框选')
    if pose_fault:
        return '运控端尚未接受物体位姿：' + str(pose_fault)
    return task_pose.get('reason', '等待共同任务处理已接受的位姿')


class Deployment:
    teach_arm = slice(13, 27)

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
        self.navigation = None
        if type(self) is Deployment and os.environ.get('H1_DIRECT_NAVIGATION') == '1':
            sys.path.insert(0, str(HERE.parents[1]))
            from realworld.localization.direct_navigation import DirectNavigation
            from nav_msgs.msg import Odometry
            from std_msgs.msg import String
            self.navigation = DirectNavigation(cfg['navigation_parameters'], policy_yaw_limit=cfg['max_yaw'])
            self.node.get_logger().info(
                f'Navigation config: {cfg["navigation_config_path"]}; '
                f'parameters={cfg["navigation_parameters"]}; effective_yaw_limit={self.navigation.yaw_limit}')
            self.nav_pose = None
            self.nav_pose_stamp = None
            self.nav_pose_at = self.nav_heartbeat_at = -float('inf')
            self.nav_session = None
            self.nav_stopped_sessions = deque(maxlen=100)
            self.sub_nav_pose = self.node.create_subscription(Odometry, '/h1/localization/odometry', self.on_nav_pose, 5)
            self.sub_nav_control = self.node.create_subscription(String, '/h1/navigation/control', self.on_nav_control, 5)
            self.nav_status_publisher = self.node.create_publisher(String, '/h1/navigation/status', 5)
            self.node.create_timer(0.2, self.publish_nav_status)
        from observe_visualization import ObservePosePublisher
        self.observe_visualization = ObservePosePublisher(self.node)
        self.controller = H1_2WholeBodyController(self.node, control_frequency=50, interpolation_order=0)
        self.kin = Kinematics(cfg)
        from object_frame import load_taught_object_frame
        self.object_axis_reference, self.object_axis_approach = (
            (None, None) if stand_only else load_taught_object_frame(cfg, self.kin))
        self.object_axis_camera_position = None
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='grasp-tracking-ik')
        self.task_adapter = None
        self.task_generation = 0
        self.future_generation = None
        self.task_hand_goal = None
        self.shared_body_target = None
        self.cartesian_torque = None
        self.cartesian_torque_sample_time = None
        self.shared_verification = 'pending'
        self.vision_object = None
        self.future = None
        self.last_ik = 0.0
        self.last_hand_publish = 0.0
        self.history = deque(maxlen=1000)
        self.state = None
        self.hand = None
        self.hand_received = float('-inf')
        self.hand_fault = None
        self.finish_requested = False
        self.vision = None
        self.vision_request_active = False
        self.vision_request_started_ros = None
        self.vision_fault = '尚未收到可信的 FoundationPose 位姿'
        self.vision_message_diagnostics = None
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
        self.execution_up = None
        self.vision_arm_reference = None
        self.grasp_posture_reference = None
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
                if cfg.get('manual_task_prompt', False):
                    from remote_prompt import RemotePrompt
                    def invalidate_vision():
                        self.vision = self.vision_object = self.vision_arm_reference = None
                    self.auto_prompt = RemotePrompt(self.node, cfg, invalidate_vision)
                elif cfg.get('auto_prompt_enabled', False):
                    from auto_prompt_ros import AutomaticPrompt
                    self.auto_prompt = AutomaticPrompt(self.node, cfg)
            except ImportError:
                print('Grasp unavailable: pose_tracker_msgs is not loaded; manual policy gates remain available.', flush=True)

    def on_body(self, msg):
        validate = self.cfg.get('validate_feedback_values', True)
        if validate and len(msg.motor_state) < 27:
            self.state = None
            return
        q = np.array([m.q for m in msg.motor_state[:27]], dtype=float)
        dq = np.array([m.dq for m in msg.motor_state[:27]], dtype=float)
        try:
            read = vector if validate else lambda values, size, name: np.asarray(values, dtype=float)
            quat = read(msg.imu_state.quaternion, 4, 'IMU quaternion')
            gyro = read(msg.imu_state.gyroscope, 3, 'IMU gyro')
            accel = read(msg.imu_state.accelerometer, 3, 'IMU acceleration')
            rpy = read(msg.imu_state.rpy, 3, 'IMU rpy')
            # Feedback is a measurement, not a command. Preserve the actual
            # angles even when encoder readings lie slightly outside limits.
            if validate:
                vector(q, 27, 'measured joint positions')
                vector(dq, 27, 'joint velocities')
            # IMU is on the torso; undo measured waist yaw for pelvis-local up.
            imu_rotation = (rotation_wxyz(quat) if validate else
                            Rotation.from_quat(quat[[1, 2, 3, 0]]).as_matrix())
            up = Rotation.from_euler('z', q[12]).as_matrix() @ imu_rotation.T @ [0, 0, 1]
        except ValueError as error:
            self.body_fault = str(error)
            if self.cfg.get('runtime_error_policy') != 'hold_last':
                self.state = None
            self.node.get_logger().error(str(error))
            return
        self.body_fault = None
        stamp = self.node.get_clock().now().nanoseconds * 1e-9
        self.state = dict(q=q, dq=dq, quat=quat, gyro=gyro, accel=accel, rpy=rpy,
                          up=up, received=time.monotonic())
        # Unitree LowState has no ROS header: this is receipt-time synchronization.
        self.history.append((stamp, q.copy()))

    def on_remote(self, msg):
        try:
            self.operator.packet(msg.wireless_remote, time.monotonic())
        except (ValueError, TypeError) as error:
            self.node.get_logger().error(f'遥控器数据无效：{error}')

    def on_nav_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = self.node.get_clock().now().nanoseconds * 1e-9 - stamp
        values = (p.x, p.y, q.x, q.y, q.z, q.w)
        norm = sum(v * v for v in values[2:])
        if msg.header.frame_id != 'map' or not all(math.isfinite(v) for v in values) or not 0.9 <= norm <= 1.1 or not -0.1 <= age <= self.navigation.pose_timeout:
            self.nav_pose = self.nav_pose_stamp = None
            return
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.nav_pose, self.nav_pose_at = (p.x, p.y, yaw), time.monotonic() - max(0., age)
        self.nav_pose_stamp = stamp

    def cancel_navigation(self):
        if getattr(self, 'navigation', None) is not None and self.nav_session is not None:
            if self.nav_session is not None:
                self.nav_stopped_sessions.append(self.nav_session)
            if self.navigation.goal is not None:
                self.navigation.stop()
            self.nav_session = None
            self.operator.move_enabled = self.operator.joystick_ready = False
            self.operator.clear_walk()

    def publish_nav_status(self):
        from std_msgs.msg import String
        msg = String()
        msg.data = json.dumps({'session': self.nav_session, 'phase': self.navigation.phase,
                               'result': self.navigation.result})
        self.nav_status_publisher.publish(msg)

    def on_nav_control(self, msg):
        try:
            data = json.loads(msg.data)
            action, session = data['action'], data['session']
            if not isinstance(session, str) or not session or len(session) > 80:
                return
            now = time.monotonic()
            if action == 'stop':
                self.nav_stopped_sessions.append(session)
                self.cancel_navigation()
            elif action == 'heartbeat' and session == self.nav_session:
                age = time.time() - float(data['time'])
                if math.isfinite(age) and abs(age) <= 1.0:
                    self.nav_heartbeat_at = now
            elif action == 'start_heading' and self.nav_session is None:
                age = time.time() - float(data['time'])
                if session in self.nav_stopped_sessions or not math.isfinite(age) or abs(age) > 1.0:
                    return
                op = self.operator
                if (self.navigation.goal is not None or self.stage != 'STAND' or op.events or
                        op.phase != 'POLICY' or op.stop_pending or
                        op.grasp_enabled or op.move_enabled or op.zero_held or now - op.received >= 0.5 or
                        max(abs(op.axes)) > 0.05 or self.state is None or now - self.state['received'] > 0.25 or
                        self.nav_pose is None or now - self.nav_pose_at > self.navigation.pose_timeout or
                        self.node.count_publishers('/h1/navigation/control') != 1 or
                        getattr(self, 'teach_active', False) or getattr(self, 'calibration_active', False)):
                    return
                self.navigation.start(float(data['x']), float(data['y']), float(data['yaw']))
                op.clear_walk()
                self.nav_session, self.nav_heartbeat_at = session, now
        except (ValueError, TypeError, KeyError, AttributeError):
            return

    def on_hand(self, msg):
        try:
            if self.cfg.get('validate_feedback_values', True):
                if len(msg.states) != 12:
                    raise ValueError('Expected exactly 12 Inspire state channels')
                q = vector([s.q for s in msg.states], 12, 'hand positions')
                if np.any((q < 0) | (q > 1)):
                    raise ValueError('Inspire state positions are outside [0,1]')
            else:
                q = np.asarray([s.q for s in msg.states], dtype=float)
            lost = np.array([s.lost for s in msg.states], dtype=np.int64)
            self.hand_fault = None
        except (ValueError, RuntimeError) as error:
            self.hand_fault = str(error) if self.cfg.get('hand_feedback_checks_enabled', True) else None
            return
        self.hand = (q, lost)
        self.hand_received = time.monotonic()

    def synchronized_q(self, stamp):
        if not self.history:
            raise ValueError('No joint state available for pose conversion')
        nearest = min(self.history, key=lambda item: abs(item[0] - stamp))
        return nearest[1]

    def on_pose(self, msg):
        self.vision = None
        self.vision_object = None
        self.vision_arm_reference = None
        matches = [o for o in msg.objects if o.id == self.cfg['object_id']]
        stamp = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                 + self.cfg.get('camera_stamp_offset_sec', 0.0))
        age = self.node.get_clock().now().nanoseconds * 1e-9 - stamp
        nearest_delta = (None if not self.history else
                         min(abs(item[0] - stamp) for item in self.history))
        self.vision_message_diagnostics = {
            'expected_id': self.cfg['object_id'],
            'received_ids': [o.id for o in msg.objects],
            'frame': msg.header.frame_id,
            'image_stamp': round(stamp, 6), 'image_age_s': round(age, 3),
            'nearest_joint_delta_s': None if nearest_delta is None else round(nearest_delta, 3),
            'match_count': len(matches),
        }
        self.vision_message_received_at = time.monotonic()
        if len(matches) == 1:
            self.vision_message_diagnostics.update(
                state=matches[0].state, trust=int(matches[0].trust), held_frames=int(matches[0].held_frames))
        self.auto_prompt_target_present = False
        try:
            if not getattr(self, 'vision_request_active', True):
                raise ValueError('当前没有视觉识别请求')
            if msg.header.frame_id != self.cfg['hand_eye']['camera_frame']:
                raise ValueError(f'Camera frame mismatch: {msg.header.frame_id!r}')
            # Convert the camera host's clock to the control computer's clock.
            # Use the corrected image instant for matching robot FK history.
            cutoff = getattr(self, 'vision_request_started_ros', None)
            if cutoff is not None and stamp < cutoff:
                raise ValueError('FoundationPose 位姿属于之前的识别请求')
            auto = getattr(self, 'auto_prompt', None)
            if auto is not None and (not auto.prompted or auto.prompt_stamp is None or stamp < auto.prompt_stamp):
                raise ValueError('等待当前请求的框选和物体位姿')
            if len(matches) != 1:
                raise ValueError('配置的物体 ID 缺失或重复')
            obj = matches[0]
            if obj.trust != obj.TRUST_OK or obj.state != 'tracking' or obj.held_frames != 0:
                raise ValueError(f'FoundationPose object is untrusted or carried without a measurement '
                                 f'(state={obj.state}, trust={obj.trust}, held_frames={obj.held_frames})')
            p = obj.pose.pose
            # Compute camera FK at image time, not at the later callback time.
            image_q = self.synchronized_q(stamp)
            hands = None if self.hand is None else self.hand[0]
            pelvis_object = self.kin.camera_object(
                image_q, [p.position.x, p.position.y, p.position.z],
                [p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z],
                hands)
            centre = pelvis_object[:3, 3]
            workspace = self.cfg['object_workspace']
            if np.any(centre < workspace['lower']) or np.any(centre > workspace['upper']):
                raise ValueError('物体超出机器人工作空间')
            foot_pelvis = np.linalg.inv(self.kin.pelvis_foot(image_q, hands))
            # Pick the camera-facing branch in the planted-foot frame, before
            # the existing jump guard. Freeze the recognition camera position.
            matrix = foot_pelvis @ pelvis_object
            axis_reference = getattr(self, 'object_axis_reference', None)
            camera_position = getattr(self, 'object_axis_camera_position', None)
            if axis_reference is not None:
                from object_frame import align_cuboid_rotation
                if camera_position is None:
                    optical_rotation = rotation_wxyz(
                        [p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z])
                    camera_position = matrix[:3, 3] - matrix[:3, :3] @ optical_rotation.T @ [
                        p.position.x, p.position.y, p.position.z]
                matrix[:3, :3], symmetry = align_cuboid_rotation(
                    matrix[:3, :3], axis_reference, self.object_axis_approach,
                    camera_position - matrix[:3, 3])
                pelvis_object[:3, :3] = foot_pelvis[:3, :3].T @ matrix[:3, :3]
                if symmetry:
                    self.node.get_logger().debug(
                        f'[object-axis] corrected cuboid symmetry branch={symmetry}; '
                        'pregrasp approaches from the recognition camera side', throttle_duration_sec=2.0)
            goal = matrix.copy()
            if self.last_visual_goal is not None:
                distance = np.linalg.norm(goal[:3, 3] - self.last_visual_goal[:3, 3])
                angle = Rotation.from_matrix(goal[:3, :3] @ self.last_visual_goal[:3, :3].T).magnitude()
                if distance > 0.10 or angle > np.deg2rad(45):
                    raise ValueError('物体位姿跳变超过 10 厘米或 45 度，需要重新识别')
            self.last_visual_goal = goal.copy()
            if axis_reference is not None:
                self.object_axis_reference = goal[:3, :3].copy()
                self.object_axis_camera_position = camera_position.copy()
            self.vision = (goal, stamp)
            self.vision_object = pelvis_object.copy()
            self.vision_image_joints = np.asarray(image_q, dtype=float).copy()
            self.vision_arm_reference = np.asarray(image_q[20:27], dtype=float).copy()
            self.vision_fault = None
            self.auto_prompt_target_present = True
            self.node.get_logger().debug(
                f'[vision-time] accepted image_stamp={stamp:.6f}, age={age:.3f}s, '
                f'task_generation={self.task_generation}', throttle_duration_sec=5.0)
        except (ValueError, KeyError) as error:
            self.vision_fault = str(error)

    def spin(self, seconds=0.0):
        end = time.monotonic() + seconds
        while True:
            try:
                self.ros.spin_once(self.node, timeout_sec=0.0)
            except Exception as error:
                if self.cfg.get('runtime_error_policy') != 'hold_last':
                    raise
                self.callback_cycle_fault = error
                self._report_cycle_error(error)
                return
            if time.monotonic() >= end or self.exit_requested:
                return
            time.sleep(min(0.001, max(0, end - time.monotonic())))

    def body_health(self):
        if self.state is None:
            raise RuntimeError('机器人身体反馈缺失或无效')
        if time.monotonic() - self.state['received'] > 0.25:
            raise RuntimeError('机器人身体反馈超时（超过 0.25 秒）')

    def lowcmd_ownership(self):
        if not self.cfg.get('interface_checks_enabled', True):
            return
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
        if level == 'error':
            message = f'\033[31m{message}\033[0m'
        elif message.startswith('[阶段]'):
            message = f'\033[33m{message}\033[0m'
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
        self.log('[阶段] 启动检查')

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
        if not self.cfg.get('hand_feedback_checks_enabled', True):
            return
        if self.hand_fault:
            raise RuntimeError(self.hand_fault)
        if self.hand is None:
            raise RuntimeError('Need at least one valid 12-channel hand feedback message')

    def hand_positions(self):
        """Use valid feedback, then last command, then the open-hand default."""
        if self.hand is not None:
            return self.hand[0].copy()
        if self.hand_command is not None:
            return self.hand_command.copy()
        return np.ones(12)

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
            if not self.debug_ready(time.monotonic()):
                deadline = time.monotonic()+self.cfg['startup_timeout']
                continue
            try:
                self.body_health()
                if time.monotonic() - self.operator.received >= 0.5:
                    raise RuntimeError(f'No fresh remote packets on {self.cfg["remote_topic"]}')
                body = self.controller.body
                if self.cfg.get('interface_checks_enabled', True) and (not body.start_control_client.service_is_ready() or not body.stop_control_client.service_is_ready()):
                    raise RuntimeError('Bridge start/stop service is unavailable')
                if self.cfg.get('interface_checks_enabled', True) and self.node.count_subscribers('/robot_cmd') < 1:
                    raise RuntimeError('No bridge subscriber on /robot_cmd')
                if self.cfg.get('interface_checks_enabled', True) and self.node.count_publishers('/robot_cmd') != 1:
                    raise RuntimeError('Another body command publisher is active')
                return
            except RuntimeError as exc:
                error = str(exc)
                if time.monotonic() >= deadline:
                    self.log(error + ' Waiting for ROS interfaces/feedback...', 'warn')
                    deadline = time.monotonic()+self.cfg['startup_timeout']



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
        changed = stage != self.stage
        self.stage, self.stage_started = stage, time.monotonic()
        if changed:
            self.last_vision_reason = None
            self.log(f"[阶段] { {'WAIT_START': '等待启动', 'STAND': '站立', 'TASK_STARTING': '开始抓取', 'FAULT_HOLD': '故障保持', 'DEFAULT_TRANSITION': '回到默认姿态', 'RETURN_DEFAULT': '返回默认姿态', 'WAIT_POLICY': '等待站立策略', 'TASK_FINISHING': '结束抓取', 'VISION_OBSERVE': '视觉定位', 'VISION_READY': '移动到视觉观察位', 'VISION_RETURN_CHEST': '返回胸前准备位', 'VISION_RETRY_OPEN': '重新识别前张手', 'VISION_RETRY_RETREAT': '重新识别前后退', 'ABOVE_OBJECT': '预抓取', 'DESCEND': '接近物体', 'CLOSE': '闭合手指', 'TEST_LIFT': '试抬', 'LIFT': '抬起', 'HOLD': '保持抓取', 'HOLD_UNVERIFIED': '保持抓取（未验证）', 'FINISH_OPEN': '松开物体', 'FINISH_OBSERVE': '返回观察位', 'FINISH_LOWER': '放下手臂', 'FINISH_DONE': '抓取流程结束', 'INITIAL': '移动到初始位', 'ELBOW_OPEN': '展开手臂', 'SAFE_LIFT': '抬高手臂', 'REGRASP_LOWER': '重新抓取前下降', 'REGRASP_OPEN': '重新抓取前张手', 'STAND_SETTLE': '稳定站立', 'HANDS_LIFT_CLEAR': '抬高手臂避障', 'HANDS_TO_CHEST': '手臂回胸前', 'OBSERVE': '观察', 'RETURN_INITIAL': '返回初始位', 'PREGRASP': '预抓取', 'APPROACH': '接近物体', 'LOWER': '下降', 'RELEASE': '松手', 'DONE': '完成'}.get(stage, stage)}")

    def arm_hold(self, reason):
        self.q_command[12:] = self.state['q'][12:]
        self.cartesian_torque = self.cartesian_torque_sample_time = None
        if hasattr(self, 'operator'):
            self.operator.grasp_enabled = False
        self.transition('FAULT_HOLD')
        self.log(f'抓取已暂停，保持站立并停止发送手部命令，原因：{reason}', 'error')

    def grasp_tick(self, now, dt):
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
        if (self.future is not None and not self.future.done()
                and now - getattr(self, 'last_ik', now) >= 2.0
                and getattr(self, 'worker_wait_logged_for', None) != self.last_ik):
            self.worker_wait_logged_for = self.last_ik
            self.log(f'{self.stage} 任务线程超过 2 秒未返回，保持上一次目标', 'warn')
        # No task stages are implemented here. GraspTask runs in one worker;
        # this servo thread only consumes targets and sends bounded commands.
        if self.future is not None and self.future.done():
            future, generation = self.future, self.future_generation
            self.future = None
            if generation != self.task_generation:
                try:
                    stale, _ = future.result()
                    stale.close()
                except Exception:
                    pass  # A cancelled generation must not affect the new task.
            else:
                adapter, command = future.result()
                self.task_adapter = adapter
                # A worker result already in flight may predate the finish key.
                # Keep its adapter, but only apply commands from the finish request.
                if not self.finish_requested or command.stage.startswith('FINISH_') or command.failed:
                    self.observe_visualization.update(adapter)
                    if command.failed:
                        raise GraspTaskFailed(command.reason)
                    if command.stage == 'FINISH_DONE':
                        self.operator.grasp_enabled = False
                        self.reset_shared_task()
                        self.transition('STAND')
                        return
                    entered_observe = command.stage == 'VISION_OBSERVE' and self.stage != 'VISION_OBSERVE'
                    if command.stage != self.stage:
                        self.transition(command.stage)
                    self.shared_body_target = command.body.copy()
                    self.task_hand_goal = command.active_hand.copy()
                    if command.cartesian_torque is None:
                        self.cartesian_torque = self.cartesian_torque_sample_time = None
                    else:
                        extra = np.asarray(command.cartesian_torque, dtype=float)
                        if extra.shape != (27,) or not np.isfinite(extra).all():
                            raise ValueError('Invalid Cartesian compensation torque from shared task')
                        self.cartesian_torque = extra
                        self.cartesian_torque_sample_time = command.cartesian_sample_time
                    self.shared_verification = command.verification
                    if command.reset_vision or entered_observe:
                        self.object_axis_camera_position = None
                        self.vision = self.vision_object = self.last_visual_goal = None
                        self.vision_arm_reference = None
                        self.auto_prompt_target_present = False
                        self.vision_request_started_ros = self.node.get_clock().now().nanoseconds * 1e-9
                        self.vision_request_active = True
                        auto = getattr(self, 'auto_prompt', None)
                        if auto is not None:
                            auto.begin()
                    auto = getattr(self, 'auto_prompt', None)
                    if command.stage == 'VISION_OBSERVE' and now >= getattr(self, 'vision_wait_log_at', 0):
                        self.vision_wait_log_at = now + 1.0
                        reason = vision_wait_reason(command, auto, self.vision_fault)
                        if reason != getattr(self, 'last_vision_reason', None):
                            self.last_vision_reason = reason
                            self.log(f'[阶段] 视觉定位 · {reason}')
                    if auto is not None and command.request_image:
                        camera = self.kin.camera_object(self.state['q'], [0., 0., 0.],
                                                        [1., 0., 0., 0.], self.hand_positions())
                        auto.tick(camera[:3, :3].T @ self.state['up'],
                                  getattr(self, 'auto_prompt_target_present', False))
        if self.future is None and now - self.last_ik >= 1 / self.cfg['task_hz']:
            snapshot = MeasuredSnapshot(
                time=now, ros_time=self.node.get_clock().now().nanoseconds * 1e-9,
                joints=self.state['q'].copy(), velocities=self.state['dq'].copy(),
                hands=self.hand_positions(), up=self.state['up'].copy(),
                object_in_pelvis=None if self.vision_object is None else self.vision_object.copy(),
                image_joints=None if self.vision_object is None else self.vision_image_joints.copy(),
                image_stamp=None if self.vision is None else float(self.vision[1]),
                contacts=None,  # No force/contact measurement is exposed by this driver.
                finish_requested=getattr(self, 'finish_requested', False),
                commanded_joints=self.q_command.copy(),
                camera_position_in_foot=(None if self.object_axis_camera_position is None else
                                         self.object_axis_camera_position.copy()),
            )
            self.future_generation = self.task_generation
            self.future = self.pool.submit(task_update, self.task_adapter, self.cfg, snapshot)
            self.last_ik = now
        if self.shared_body_target is not None:
            # The shared IK includes torso_joint when waist motion is enabled.
            # Send that target through the same rate limiter as the arms.
            start = 12 if self.cfg.get('allow_waist', False) else 13
            self.q_command[start:27] = bounded_step(self.q_command[start:27], self.shared_body_target[start:27],
                                                    self.cfg['max_arm_speed'], dt)
        if self.task_hand_goal is not None:
            active = slice(6, 12) if self.cfg.get('grasp_side') == 'left' else slice(0, 6)
            self.hand_command[active] = check_hand_target(self.task_hand_goal, 6)

    def publish_hand_targets(self, now):
        """Keep hands open outside the grasp and hold stages."""
        if self.stage == 'FAULT_HOLD' or now - self.last_hand_publish < .05:
            return
        if self.hand_command is None:
            if self.hand is None or now - self.hand_received > .25:
                return
            self.hand_command = self.hand[0].copy()
        self.hand_health()
        if self.cfg.get('interface_checks_enabled', True):
            if (self.node.count_publishers('/inspire/cmd') != 1
                    or self.node.count_subscribers('/inspire/cmd') == 0):
                raise RuntimeError('Missing Inspire driver or competing hand command publisher')
        # Inspire normalization: flexion open = 1, thumb rotation open = 0.
        open_hand = [1., 1., 1., 1., 1., 0.]
        inactive = slice(0, 6) if self.cfg.get('grasp_side') == 'left' else slice(6, 12)
        self.hand_command[inactive] = open_hand
        grip_stages = {'CLOSE', 'TEST_LIFT', 'REGRASP_LOWER', 'REGRASP_OPEN',
                       'LIFT', 'HOLD', 'HOLD_UNVERIFIED', 'LOWER', 'DONE'}
        if self.operator.phase != 'POLICY' or self.stage not in grip_stages:
            self.hand_command[:] = open_hand * 2
        self.hand_command = check_hand_target(self.hand_command, 12)
        self.controller.send_hand_cmd(left=self.hand_command[6:].tolist(), right=self.hand_command[:6].tolist())
        self.last_hand_publish = now

    def start_body(self):
        from bridge_interface.srv import SetDefaultPosition
        self.body_health()
        self.lowcmd_ownership()
        if self.cfg.get('interface_checks_enabled', True) and self.node.count_publishers('/robot_cmd') != 1:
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
        self.service(self.controller.body.start_control_client, request)
        self.q_command = self.cfg['default_q'].copy()
        self.policy.reset()
        self.transition('DEFAULT_TRANSITION')

    def stop_body(self):
        self.reset_shared_task()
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

    def reset_shared_task(self, *, preserve_task=False):
        self.object_axis_camera_position = None
        self.finish_requested = False
        self.observe_visualization.clear()
        auto = getattr(self, 'auto_prompt', None)
        if auto is not None:
            auto.cancel()
        self.auto_prompt_target_present = False
        # Finish reuses the existing FK model and IK worker. Recreating them
        # here makes an operator key trigger configuration/model compilation
        # while the standing controller must continue publishing at 50 Hz.
        if not preserve_task:
            self.task_generation += 1
            pending, adapter = self.future, self.task_adapter
            self.future = self.future_generation = None
            self.task_adapter = None
            if pending is None:
                if adapter is not None:
                    adapter.close()
            else:
                def discard_result(future):
                    stale = adapter
                    try:
                        if not future.cancelled():
                            stale, _ = future.result()
                    except Exception:
                        pass
                    finally:
                        if stale is not None:
                            stale.close()
                pending.add_done_callback(discard_result)
                pending.cancel()
        self.task_hand_goal = self.shared_body_target = None
        self.cartesian_torque = self.cartesian_torque_sample_time = None
        self.shared_verification = 'pending'
        self.vision_request_active = False
        self.vision_request_started_ros = self.node.get_clock().now().nanoseconds * 1e-9
        self.vision = self.vision_object = self.last_visual_goal = None
        self.vision_arm_reference = None
        self.vision_fault = '任务已重置，等待新的视觉请求'
        self.last_ik = float('-inf')
        # Running IK cannot be interrupted safely. Its detached completion only
        # disposes the old adapter; it can never publish into the new task.

    def cancel_grasp(self, reason='operator request'):
        if getattr(self, 'finish_requested', False):
            return
        self.reset_shared_task(preserve_task=True)
        self.finish_requested = True
        self.operator.grasp_enabled = True
        self.hand_command = self.hand_positions()
        self.q_command[13:27] = self.state['q'][13:27]
        self.execution_up = None
        self.last_visual_goal = None
        self.grasp_posture_reference = None
        self.vision_arm_reference = None
        self.vision = None
        self.transition('TASK_FINISHING')

    def begin_grasp(self):
        from grasp_core import calibration
        if getattr(self, 'navigation', None) is not None and (
                self.nav_session is not None or self.operator.move_enabled or self.stage != 'STAND'):
            raise RuntimeError('Stop navigation and manual walking, then wait for STAND before grasp')
        self.reset_shared_task()
        if self.stand_only:
            raise RuntimeError('Grasp is disabled by --stand-only')
        calibration(self.cfg)
        self.hand_health()
        if not self.vision_available or (self.cfg.get('interface_checks_enabled', True) and self.node.count_publishers(self.cfg['pose_topic']) == 0):
            raise RuntimeError('FoundationPose publisher/messages are unavailable')
        if self.cfg.get('interface_checks_enabled', True) and (self.node.count_subscribers('/inspire/cmd') == 0
                or self.node.count_publishers('/inspire/cmd') != 1):
            raise RuntimeError('Missing Inspire driver or competing hand command publisher')
        self.hand_command = self.hand_positions()
        self.task_hand_goal = (self.hand_command[6:] if self.cfg.get('grasp_side') == 'left'
                               else self.hand_command[:6]).copy()
        self.shared_body_target = self.q_command.copy()
        self.vision = self.vision_object = self.last_visual_goal = None
        self.operator.grasp_enabled = True
        self.transition('TASK_STARTING')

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
                        self.cancel_grasp(reason='ENABLE_POLICY while running')
                    else:
                        self.q_command = self.cfg['default_q'].copy()
                        self.transition('STAND')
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
                elif event in DIRECTION_STEPS:
                    if getattr(self, 'calibration_active', False):
                        if event in ('DIRECTION_UP', 'DIRECTION_DOWN'):
                            try:
                                self.calibration_select(1 if event == 'DIRECTION_UP' else -1, now)
                            except RuntimeError as error:
                                self.log(f'Hand-eye point not selected: {error}', 'warn')
                    elif self.operator.step_walk(event, now):
                        self.node.get_logger().debug(f'[teleop] step velocity={self.operator.step_velocity} m/s')
                elif event == 'TOGGLE_MOVE' and getattr(self, 'calibration_active', False):
                    self.log('Walking disabled in hand-eye mode.', 'warn')
                elif event == 'TOGGLE_GRASP' and getattr(self, 'calibration_active', False):
                    self.log('Grasp disabled in hand-eye mode.', 'warn')
                elif event == 'TOGGLE_MOVE':
                    self.operator.move_enabled = not self.operator.move_enabled
                    self.operator.joystick_ready = False
                    self.operator.clear_walk()
                    self.node.get_logger().debug(f'[teleop] move_enabled={self.operator.move_enabled}')
                elif event == 'TOGGLE_GRASP':
                    if self.operator.grasp_enabled:
                        self.cancel_grasp(reason='TOGGLE_GRASP')
                    else:
                        try:
                            self.begin_grasp()
                        except (RuntimeError, ValueError) as error:
                            self.log(f'Grasp not enabled: {error}', 'warn')
                    self.node.get_logger().debug(f'[teleop] arm_reaching_active={self.operator.grasp_enabled}')
                elif event == 'RESET' and getattr(self, 'calibration_active', False):
                    self.calibration_exit('B pressed')
                elif event == 'RESET':
                    self.operator.move_enabled = self.operator.joystick_ready = False
                    self.cancel_grasp(reason='RESET')
                    self.node.get_logger().debug('[teleop] reset command')

    def update_teach_mode(self, now):
        """Return whether arms must stay compliant; never resume PD from stale state."""
        held = (self.operator.teach_held and now - self.operator.received < 0.5)
        fresh = self.state is not None and now - self.state.get('received', -float('inf')) <= 0.25
        if getattr(self, 'teach_active', False):
            if not held and fresh:
                self.q_command[self.teach_arm] = self.state['q'][self.teach_arm].copy()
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
                self.q_command[self.teach_arm] = self.state['q'][self.teach_arm].copy()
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
        if np.any(np.asarray(self.cfg['kd'])[self.teach_arm] <= 0):
            self.operator.teach_needs_release = True
            self.log('Teach not enabled: all arm damping gains must be positive.', 'error')
            return False
        self.teach_active = True
        self.calibration_goal = None
        self.operator.move_enabled = self.operator.joystick_ready = False
        self.operator.events.clear()
        self.q_command[self.teach_arm] = self.state['q'][self.teach_arm].copy()
        self.log('Teach ON: teaching arm Kp=0, damping and gravity compensation; release L2+Y to hold.')
        return True

    def control_tick(self, now, dt):
        """The single guarded policy + motor publication path."""
        if self.exit_requested:
            return
        nav_running = getattr(self, 'navigation', None) is not None and self.nav_session is not None
        if nav_running and (self.operator.events or self.operator.stop_pending or self.operator.zero_held or
                            now - self.operator.received >= 0.5 or max(abs(self.operator.axes)) > 0.05):
            blocked = any(event in ('TOGGLE_GRASP', 'RESET') for event, _ in self.operator.events)
            if blocked:
                self.operator.events = deque((event, stamp) for event, stamp in self.operator.events
                                             if event not in ('TOGGLE_GRASP', 'RESET'))
            self.cancel_navigation()
            if blocked:
                self.log('Navigation cancelled; confirm the robot has stopped before pressing X to grasp.', 'warn')
        self.operator_tick(now)
        if self.operator.stop_pending or self.exit_requested:
            return
        if self.operator.phase in ('DEFAULT_TRANSITION', 'WAIT_POLICY'):
            self.publish_hand_targets(now)
            return
        if self.operator.phase != 'POLICY':
            return
        if self.cfg.get('interface_checks_enabled', True) and self.node.count_publishers('/robot_cmd') != 1:
            raise RuntimeError('Another body command publisher appeared')
        if self.cfg.get('interface_checks_enabled', True) and self.operator.grasp_enabled and self.node.count_publishers('/inspire/cmd') != 1:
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
        if getattr(self, 'navigation', None) is not None and self.nav_session is not None:
            if (now - self.nav_heartbeat_at > 0.5 or self.operator.phase != 'POLICY' or
                    self.node.count_publishers('/h1/navigation/control') != 1 or
                    self.operator.move_enabled or self.operator.grasp_enabled or
                    getattr(self, 'teach_active', False) or getattr(self, 'calibration_active', False)):
                self.cancel_navigation()
                command = np.zeros(3, dtype=np.float32)
            else:
                command = np.asarray(self.navigation.command(self.nav_pose, now - self.nav_pose_at, self.nav_pose_stamp), dtype=np.float32)
                if self.navigation.goal is None:
                    self.cancel_navigation()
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
        except GraspTaskFailed as error:
            self.arm_hold(error)
        except (RuntimeError, ValueError) as error:
            if self.cfg.get('runtime_error_policy') == 'hold_last':
                raise
            self.arm_hold(error)
        self.publish_hand_targets(now)
        clipped = clip_body_target(self.cfg, self.q_command)
        limited = np.flatnonzero(clipped != self.q_command)
        if limited.size:
            details = ', '.join(f'{JOINT_NAMES[i]}: {self.q_command[i]:.5f}->{clipped[i]:.5f}'
                                for i in limited)
            self.node.get_logger().warning(f'Body target clipped to bridge joint limits: {details}',
                                           throttle_duration_sec=2.0)
        self.q_command[:] = clipped
        self.kin.update(self.state['q'], None if self.hand is None else self.hand[0])
        self.kin.model.opt.gravity[:] = -9.81 * self.state['up']
        tau = self.kin.gravity_torque()
        kp = self.cfg['kp']
        if teaching:
            kp = kp.copy()
            kp[self.teach_arm] = 0.0
            if now - self.state['received'] > 0.25:
                # Do not apply a gravity estimate computed from stale feedback.
                tau[self.teach_arm] = 0.0
        if self.operator.stop_pending or self.exit_requested:
            return
        extra = self.cartesian_extra_torque(now, teaching, kp, tau)
        if extra is not None:
            tau = tau + extra
        body = self.controller.body
        body.cmd.hold_position = False
        body.cmd.duration = 1 / self.cfg['control_hz']
        body.send_cmd(self.q_command, target_tau=tau, target_kp=kp, target_kd=self.cfg['kd'])

    def cartesian_extra_torque(self, now, teaching, kp, gravity):
        """Return budget-limited additional torque for the current servo cycle."""
        compensation = self.cfg.get('cartesian_compensation') or {}
        if not compensation.get('enabled', False):
            return None
        if (teaching or getattr(self, 'calibration_active', False)
                or not self.operator.grasp_enabled
                or self.stage in ('STAND', 'FAULT_HOLD')):
            return None
        return fresh_additional_torque(
            getattr(self, 'cartesian_torque', None),
            getattr(self, 'cartesian_torque_sample_time', None),
            now, float(compensation['max_sample_age_sec']),
            gravity, kp, self.cfg['kd'], self.q_command,
            self.state['q'], self.state['dq'], self.cfg['motor_torque_limits'])

    def _report_cycle_error(self, error):
        now = time.monotonic()
        if now - getattr(self, '_cycle_error_log_at', -float('inf')) >= 2.:
            self._cycle_error_log_at = now
            self.log(f'Cycle skipped; keeping last valid targets: {type(error).__name__}: {error}', 'warn')

    def _control_cycle(self, now, dt):
        """Roll back local target edits when a cycle cannot produce valid output."""
        previous = {}
        for name in ('q_command', 'hand_command'):
            value = getattr(self, name, None)
            previous[name] = None if value is None else value.copy()
        previous_phase = self.operator.phase
        stop_requested = getattr(self.operator, 'stop_pending', False)
        try:
            if stop_requested:
                self.cancel_navigation()
                self.operator_tick(now)
                return
            callback_error = getattr(self, 'callback_cycle_fault', None)
            if callback_error is not None:
                self.callback_cycle_fault = None
                raise callback_error
            if self.operator.phase == 'POLICY':
                self.body_health()
                if getattr(self, 'body_fault', None):
                    raise ValueError(self.body_fault)
            self.control_tick(now, dt)
        except DebugNotReady:
            self.cancel_navigation()
            self.debug_ready(time.monotonic())
        except Exception as error:
            self.cancel_navigation()
            if self.cfg.get('runtime_error_policy') != 'hold_last':
                raise
            for name, value in previous.items():
                setattr(self, name, value)
            if not stop_requested:
                self.operator.phase = previous_phase
            self._report_cycle_error(error)

    def run(self):
        self.policy.reset()
        # Discard keys accumulated during preflight: require a fresh operator action.
        self.operator.reset()
        self.transition('WAIT_START')
        previous = time.monotonic()
        deadline = previous
        while not self.exit_requested:
            self.spin()
            now = time.monotonic()
            dt, previous = now - previous, now
            self._control_cycle(now, dt)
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
        pending = self.future
        self.pool.shutdown(wait=True, cancel_futures=True)
        adapters = [] if self.task_adapter is None else [self.task_adapter]
        if pending is not None and pending.done() and not pending.cancelled():
            try:
                adapter, _ = pending.result()
                if not any(adapter is item for item in adapters):
                    adapters.append(adapter)
            except Exception:
                pass
        for adapter in adapters:
            adapter.close()
        self.node.destroy_node()
        self.ros.shutdown()


def main(args=None, deployment_type=Deployment):
    args = arguments() if args is None else args
    if getattr(args, 'task_dir', None) is not None:
        args.config = args.task_dir.expanduser().resolve() / 'task.yaml'
    sys.path.insert(0, str(args.sim_root.resolve() / 'src'))
    # Lazy imports keep --help independent of ROS/model installation.
    global np, Rotation, Kinematics, JOINT_NAMES, vector, rotation_wxyz
    global check_body_target, clip_body_target, bounded_step, check_hand_target, MeasuredSnapshot, task_update
    from task_adapter import MeasuredSnapshot, task_update
    import numpy as np
    from scipy.spatial.transform import Rotation
    from grasp_core import (Kinematics, JOINT_NAMES, vector, rotation_wxyz, check_body_target, clip_body_target, check_hand_target,
                            bounded_step, calibration, load_settings, make_policy)
    cfg = load_settings(args.config, args.sim_root, getattr(args, 'policy', ''))
    if deployment_type is Deployment and os.environ.get('H1_DIRECT_NAVIGATION') == '1':
        sys.path.insert(0, str(HERE.parents[1]))
        from realworld.localization.direct_navigation import CONFIG_PATH, load_navigation_config
        cfg['navigation_config_path'] = str(CONFIG_PATH)
        cfg['navigation_parameters'] = load_navigation_config(CONFIG_PATH)
        print(f'Navigation config: {CONFIG_PATH}; parameters={cfg["navigation_parameters"]}', flush=True)
    if not args.execute or deployment_type is not Deployment:
        print(f"Grasp side: {cfg['grasp_side']}", flush=True)
    if cfg['observation_camera'] == 'head' and not args.stand_only:
        from h1_2_wbc.configuration import load_real_grasp_config
        head_profile = load_real_grasp_config(cfg['grasp_program'], cfg['object_asset'], cfg['tuning_file'], side=cfg.get('grasp_side', 'right'))
        if not head_profile.task.get('vision_observation_arm'):
            raise ValueError('Head camera requires task.vision_observation_arm; wrist-camera IK cannot position a head camera')
    if not args.execute or deployment_type is not Deployment:
        print(f"Observation camera: {cfg['observation_camera']}; frame: {cfg['hand_eye']['camera_frame']}", flush=True)
    cfg['manual_task_prompt'] = bool(getattr(args, 'task_dir', None))
    if cfg['manual_task_prompt'] and deployment_type is Deployment and not args.stand_only:
        from h1_2_wbc.configuration import load_real_grasp_config, asset_path
        profile = load_real_grasp_config(cfg['grasp_program'], cfg['object_asset'], cfg['tuning_file'], side=cfg.get('grasp_side', 'right'))
        from h1_2_wbc.configuration import teaching_path
        taught = teaching_path(cfg['tuning_file'], cfg['grasp_side'])
        if not profile.task.get('teaching_side'):
            taught = Path(cfg['tuning_file']).with_name(Path(cfg['tuning_file']).stem + '_taught.yaml')
        pose = profile.task.grasp_pose
        pose_path = Path(pose).expanduser() if pose else None
        if pose_path is not None and not pose_path.is_absolute():
            project_pose = args.sim_root.resolve() / pose_path
            pose_path = project_pose if project_pose.is_file() else asset_path(pose_path)
        if not taught.is_file() or pose_path is None or not pose_path.is_file():
            raise ValueError(f'Task has no complete taught grasp pose: {taught}; teach the task first')
    if not args.execute or deployment_type is not Deployment:
        print(f"Policy: {cfg['policy']} (config: {cfg['policy_config']})", flush=True)
    if args.ik_method is not None:
        cfg['ik_method'] = args.ik_method
    cfg['calibration_waypoints'] = str(args.sim_root.resolve() / 'config/calibration/hand_eye_waypoints_sim.json')
    policy, kin = make_policy(cfg), Kinematics(cfg)
    q = cfg['default_q'].copy()
    if not args.execute and not args.preflight:
        samples = []
        for _ in range(25):
            start = time.perf_counter()
            clip_body_target(cfg, np.r_[policy.step(q, np.zeros(27), [1, 0, 0, 0], [0, 0, 0],
                                                   [0, 0, 9.81], [0, 0, 0]), q[12:]])
            samples.append(time.perf_counter() - start)
        print(f'Offline inference: 339 -> 12, 50 Hz; max {max(samples)*1000:.2f} ms; '
              f'provider={policy.session.get_providers()}', flush=True)
        if max(samples) >= 1 / cfg['control_hz']:
            raise RuntimeError('Offline inference exceeded the 20 ms policy budget')
    policy.reset()
    kin.update(q)
    if not args.execute and not args.preflight:
        print(f"Joint order matches bridge; kinematic model nq={kin.model.nq}; program={cfg['grasp_program']}", flush=True)
        from task_adapter import RealTaskAdapter
        adapter = RealTaskAdapter(cfg, MeasuredSnapshot(
            0., 0., q.copy(), np.zeros(27), np.ones(12), np.array([0., 0., 1.])))
        try:
            print(f'Shared task: {type(adapter.task).__module__}.{type(adapter.task).__name__}; '
                  f'IK={type(adapter.task.motion.ik).__name__}; method={adapter.task.motion.ik_method}; '
                  'ik_frame=pelvis; vision_frame=pelvis; '
                  f'verification={adapter.task.verification_mode}',
                  flush=True)
        finally:
            adapter.close()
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
        deployment = deployment_type(cfg, policy, args.stand_only)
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

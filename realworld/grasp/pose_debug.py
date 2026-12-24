#!/usr/bin/env python3
"""Real pose teaching and FoundationPose capture; never starts a GraspTask.

Launch through run.sh --pose-debug. Saving uses services in the running process,
so a second terminal never creates another actuator command publisher.
"""
from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import time
from datetime import datetime
from zoneinfo import ZoneInfo

import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from h1_2_wbc.joints import JOINT_NAMES
from h1_2_wbc.configuration import teaching_path

import real_grasp as deploy

SERVICE_ROOT = '/h1_2_pose_debug'


def atomic_text(path, text):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                     prefix='.' + path.name, delete=False) as stream:
        temporary = Path(stream.name)
        stream.write(text)
    try:
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def matrix_pose(matrix):
    return dict(position_m=matrix[:3, 3].tolist(), quaternion_wxyz=Rotation.from_matrix(
        matrix[:3, :3]).as_quat()[[3, 0, 1, 2]].tolist())


def teaching_foot_poses(pelvis_foot, foot_object, pelvis_wrist, pelvis_hand):
    foot_pelvis = np.linalg.inv(pelvis_foot)
    foot_wrist = foot_pelvis @ pelvis_wrist
    foot_hand = foot_pelvis @ pelvis_hand
    object_foot = np.linalg.inv(foot_object)
    return foot_wrist, foot_hand, object_foot @ foot_wrist, object_foot @ foot_hand


def hand_angles(model, names, values):
    ranges = np.array([model.joint(name).range for name in names])
    return ranges[:, 1] - np.asarray(values) * (ranges[:, 1] - ranges[:, 0])


class PoseDebugDeployment(deploy.Deployment):
    @property
    def side(self):
        return self.cfg.get('grasp_side', 'right')

    @property
    def teach_arm(self):
        return slice(13, 20) if self.side == 'left' else slice(20, 27)

    @property
    def hand_slice(self):
        return slice(6, 12) if self.side == 'left' else slice(0, 6)

    @property
    def overlay_path(self):
        return teaching_path(self.cfg['tuning_file'], self.side)

    def __init__(self, cfg, policy, stand_only):
        if stand_only:
            raise ValueError('--stand-only cannot be used with --pose-debug')
        # Retain the existing ownership checks for this new hardware tool.
        cfg = dict(cfg, interface_checks_enabled=True, validate_feedback_values=False)
        super().__init__(cfg, policy, False)
        from h1_2_wbc.configuration import load_real_grasp_config
        from std_srvs.srv import Trigger
        self.profile = load_real_grasp_config(cfg['grasp_program'], cfg['object_asset'], cfg['tuning_file'], side=cfg.get('grasp_side', 'right'))
        from task_adapter import active_joints
        self.observation_arm = active_joints(self.profile.task.vision_observation_arm, self.side, arm=True)
        self.debug_observing = True
        self.settled_since = None
        self.recorded_object = None
        self.taught_pair = {}
        self.hand_received = -float('inf')
        self.debug_hand_target = np.ones(12)
        self.debug_hand_target[[5, 11]] = 0.0  # thumb rotation upper limit; all flexion lower limits
        self.observe_hand_target = self.debug_hand_target.copy()
        self.debug_hold_arms = None
        self.save_services = [self.node.create_service(
            Trigger, SERVICE_ROOT + '/save_' + kind,
            lambda request, response, kind=kind: self.save_service(kind, response))
            for kind in ('object', 'observation', 'pregrasp', 'grasp')]

    def print_summary(self):
        self.log(f'真机抓姿调试；遥控话题={self.cfg["remote_topic"]}；命令所有权检查已开启。'
                 'L2+START 启动默认位过渡，结束后 L1+R1+A 启用站立策略并开始观察。'
                 'X=重新观察，B=保持，L2+Y=所选手臂示教；行走和 Y 单键标定关闭。'
                 'L1+Up+A 或 L2+Up+Left 停止身体控制。')
        self.log('POSE DEBUG: observation and teaching only; X=reobserve, B=hold, walking disabled. '
                 'After policy enable, moves to saved observation arm; call save_object to record FoundationPose. '
                 'Hold L2+Y for 0.5s: SELECTED ARM Kp=0 with damping/gravity; legs stay on standing policy. '
                 'During observation and teaching both hands use the open pose. '
                 'Inspire remains in position control; normal grasp keeps its existing closed-finger targets.')

    def on_hand(self, msg):
        previous = self.hand
        super().on_hand(msg)
        if self.hand is not previous:
            self.hand_received = time.monotonic()

    def fresh_measurements(self, now):
        if self.state is None or now - self.state['received'] > .25 or getattr(self, 'body_fault', None):
            raise ValueError('Need fresh valid body feedback (<=0.25s)')
        if self.hand is None or now - self.hand_received > .25:
            raise ValueError('Need fresh valid Inspire feedback (<=0.25s); no command fallback for saving')
        # Teaching captures measured joint angles even outside command limits.
        # Outgoing commands still use the shared clipping/finite-value filters.
        return self.state['q'].copy(), self.hand[0].copy()

    def begin_grasp(self):
        # X can only request another observation, never execute a grasp.
        if self.recorded_object is not None:
            self.log('Reobserving: replacing the recorded reference; keep the object fixed afterward.')
        self.reset_shared_task()
        self.recorded_object = None
        self.taught_pair.clear()
        self.debug_observing = True
        self.settled_since = None
        self.transition('STAND')

    def cancel_grasp(self, reason='operator request'):
        self.reset_shared_task()
        self.debug_observing = False
        self.settled_since = None
        if self.state is not None and time.monotonic() - self.state['received'] <= .25:
            self.q_command[13:27] = self.state['q'][13:27].copy()
            self.debug_hold_arms = self.q_command[13:27].copy()
        self.transition('STAND')
        self.log('Pose debug holding measured arms: ' + reason)

    def calibration_enter(self, now):
        self.log('Y alone has no action in pose debug; hold L2+Y for arm teaching.')

    def operator_tick(self, now):
        previous_phase = self.operator.phase
        super().operator_tick(now)
        self.operator.move_enabled = self.operator.joystick_ready = False
        if self.operator.phase == 'POLICY' and previous_phase != 'POLICY':
            self.debug_observing = True
            self.settled_since = None
        # Re-enabling the policy must not replace a manually taught left arm.
        if self.debug_hold_arms is not None and not self.debug_observing:
            self.q_command[13:27] = self.debug_hold_arms

    def update_teach_mode(self, now):
        was_teaching = self.teach_active
        teaching = super().update_teach_mode(now)
        if teaching:
            self.debug_observing = False
            self.settled_since = None
            self.vision_request_active = False
            if not was_teaching and self.auto_prompt is not None:
                self.auto_prompt.cancel()
        elif was_teaching:
            self.debug_hold_arms = self.q_command[13:27].copy()
        return teaching

    def publish_hand_targets(self, now):
        if self.hand_command is None:
            if self.hand is None or now - self.hand_received > .25:
                return
            self.hand_command = self.hand[0].copy()
        target = self.observe_hand_target if self.debug_observing else self.debug_hand_target
        self.hand_command[self.hand_slice] = target[self.hand_slice]
        super().publish_hand_targets(now)

    def grasp_tick(self, now, dt):
        # Hardware calibration only. There is deliberately no task_update(),
        # task adapter, IK worker, descent, close or lift in this tool.
        if self.stage != 'STAND':
            return
        if self.debug_observing:
            if self.state is None or now - self.state['received'] > .25:
                raise ValueError('Cannot observe with stale body feedback')
            indices = [JOINT_NAMES.index(name) for name in self.observation_arm]
            goal = np.array(list(self.observation_arm.values()), dtype=float)
            self.q_command[indices] = deploy.bounded_step(
                self.q_command[indices], goal, self.cfg['max_arm_speed'], min(max(dt, 0.), .02))
            if self.hand is None or now - self.hand_received > .25:
                self.settled_since = None
                self.vision_request_active = False
                self.node.get_logger().warning('Waiting for fresh hand feedback before observation',
                                               throttle_duration_sec=3.)
                return
            if self.settled_since is None:
                self.settled_since = now
            if now - self.settled_since < .5:
                return
            if not self.vision_request_active:
                self.vision = self.vision_object = self.last_visual_goal = None
                self.vision_request_started_ros = self.node.get_clock().now().nanoseconds * 1e-9
                self.vision_request_active = True
                if self.auto_prompt is not None:
                    self.auto_prompt.begin()
                self.log('Requesting a fresh FoundationPose measurement.')
            if self.auto_prompt is not None:
                camera = self.kin.camera_object(self.state['q'], [0., 0., 0.], [1., 0., 0., 0.],
                                                self.hand_positions())
                self.auto_prompt.tick(camera[:3, :3].T @ self.state['up'], self.auto_prompt_target_present)
            if now - getattr(self, 'debug_wait_log', -float('inf')) > 3.:
                self.debug_wait_log = now
                self.log('FoundationPose candidate: ' + (str(self.vision_fault) if self.vision_fault else
                         'valid; inspect visually and call --save-object to record'))

    def on_pose(self, msg):
        if not self.debug_observing or not self.vision_request_active or self.operator.teach_held:
            return
        super().on_pose(msg)

    def save_object(self):
        now = time.monotonic()
        if (self.operator.phase != 'POLICY' or self.operator.stop_pending or self.exit_requested
                or self.stage != 'STAND' or not self.debug_observing
                or not self.vision_request_active or self.teach_active or self.operator.teach_held):
            raise ValueError('Object capture requires active observation, standing policy and released L2+Y')
        if now - self.operator.received >= .5:
            raise ValueError('Remote feedback is stale')
        self.lowcmd_ownership()
        self.fresh_measurements(now)
        if self.vision is None or self.vision_object is None:
            raise ValueError('No valid current FoundationPose candidate: ' + str(self.vision_fault))
        foot_object, stamp = self.vision
        age = self.node.get_clock().now().nanoseconds * 1e-9 - stamp
        if not np.isfinite(age) or age < -0.1:
            raise ValueError(f'FoundationPose timestamp is invalid or in the future: age={age:.3f}s')
        delta = min((abs(item[0] - stamp) for item in self.history), default=float('inf'))
        if delta > float(self.cfg['sync_tolerance']):
            raise ValueError(f'FoundationPose/joint time mismatch: {delta:.3f}s')
        if not (np.isfinite(foot_object).all() and np.isfinite(self.vision_object).all()
                and np.isfinite(self.vision_image_joints).all()):
            raise ValueError('FoundationPose candidate or image-time joints contain non-finite values')
        # Store in a planted-right-foot frame, so lowering/moving the camera
        # after observation cannot drag the frozen object along with the hand.
        payload = dict(object_asset=self.cfg['object_asset'], image_stamp=stamp,
                       frame='right_ankle_roll_link', pose=matrix_pose(foot_object),
                       object_in_pelvis_at_image=matrix_pose(self.vision_object),
                       right_foot_object=foot_object.tolist(),
                       image_joint_positions_rad=self.vision_image_joints.tolist())
        path = self.overlay_path.parent / 'taught' / f'observed_object_{self.side}.json'
        atomic_text(path, json.dumps(payload, indent=2, allow_nan=False) + '\n')
        self.taught_pair.clear()
        self.recorded_object = dict(foot_object=foot_object.copy(), image_stamp=stamp,
                                    image_q=self.vision_image_joints.copy(),
                                    pelvis_object=self.vision_object.copy())
        self.debug_observing = False
        self.vision_request_active = False
        self.debug_hold_arms = self.q_command[13:27].copy()
        if self.auto_prompt is not None:
            self.auto_prompt.cancel()
        self.log(f'物体位置已记录：right_foot XYZ={foot_object[:3, 3].round(5).tolist()} m；'
                 f'图像年龄={age:.3f}s，{path}。保持观察姿态，不执行抓取。物块和支撑右脚须保持不动；'
                 '可按住 L2+Y 调整所选手臂，松键后保存；X 重新观察。')
        return str(path)

    def save_service(self, kind, response):
        try:
            response.message = str(self.save_object() if kind == 'object' else
                                   self.save_observation() if kind == 'observation' else self.save_pose(kind))
            response.success = True
            self.log('Saved ' + kind + ': ' + response.message)
        except (ValueError, RuntimeError, OSError) as error:
            response.success, response.message = False, str(error)
            self.log('Save rejected: ' + str(error), 'warn')
        return response

    def save_observation(self):
        now = time.monotonic()
        if (self.operator.phase != 'POLICY' or self.operator.stop_pending or self.exit_requested
                or self.stage != 'STAND' or self.teach_active or self.operator.teach_held
                or self.debug_observing):
            raise ValueError('Hold a manually adjusted pose and release L2+Y before saving observation')
        if now - self.operator.received >= .5:
            raise ValueError('Remote feedback is stale')
        self.lowcmd_ownership()
        q, _ = self.fresh_measurements(now)
        pose = {}
        for name in JOINT_NAMES[self.teach_arm]:
            value = float(q[JOINT_NAMES.index(name)])
            low, high = self.kin.model.joint(name).range
            if not np.isfinite(value) or not low <= value <= high:
                raise ValueError('Invalid observation joint target: ' + name)
            pose[name] = value
        path = self.overlay_path
        overlay = (yaml.safe_load(path.read_text()) or {}) if path.exists() else {}
        if overlay.get('capture_object_asset', self.cfg['object_asset']) != self.cfg['object_asset']:
            raise ValueError('Existing taught overlay belongs to another object')
        if overlay.get('side', self.side) != self.side:
            raise ValueError('Existing taught overlay belongs to another hand')
        overlay['side'] = self.side
        overlay['capture_object_asset'] = self.cfg['object_asset']
        overlay.setdefault('task', {})['vision_observation_arm'] = pose
        atomic_text(path, yaml.safe_dump(overlay, allow_unicode=True, sort_keys=False))
        self.observation_arm = pose
        return f'{path}; observation saved; X reobserves using this pose'

    def save_pose(self, kind):
        now = time.monotonic()
        if (self.operator.phase != 'POLICY' or self.stage != 'STAND'
                or self.teach_active or self.operator.teach_held or self.debug_observing):
            raise ValueError('Finish object observation and release L2+Y before saving')
        if now - self.operator.received >= .5:
            raise ValueError('Remote feedback is stale')
        self.lowcmd_ownership()
        q, hands = self.fresh_measurements(now)
        from task_adapter import hand_joint_names
        from grasp_core import transform
        names = hand_joint_names(self.side)
        angles = hand_angles(self.kin.model, names, hands[self.hand_slice])
        fingers = dict(zip(names, angles.tolist()))
        stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_%f')
        directory = self.overlay_path.parent / 'taught'
        overlay_path = self.overlay_path
        overlay = yaml.safe_load(overlay_path.read_text()) if overlay_path.exists() else {}
        if overlay.get('capture_object_asset', self.cfg['object_asset']) != self.cfg['object_asset']:
            raise ValueError('Existing taught overlay belongs to another object')
        if overlay.get('side', self.side) != self.side:
            raise ValueError('Existing taught overlay belongs to another hand')
        overlay['side'] = self.side
        overlay['capture_object_asset'] = self.cfg['object_asset']
        task = overlay.setdefault('task', {})
        payload = dict(captured_local=stamp + ' Asia/Shanghai', joint_positions_rad=q.tolist(),
                       hand_positions_normalized=hands.tolist(), finger_positions_rad=fingers)
        path = directory / f'{kind}_{self.side}_{stamp}.json'
        if self.recorded_object is None:
            raise ValueError('No recorded FoundationPose object; observe and call --save-object')
        self.kin.update(q, hands)
        wrist = self.kin.measured_wrist()
        base = self.kin.data.body(self.side + '_base_link')
        hand_base = transform(base.xmat.reshape(3, 3), base.xpos)
        pelvis_foot = self.kin.pelvis_foot(q, hands)
        foot_object = self.recorded_object['foot_object']
        foot_wrist, foot_hand_base, relative, relative_base = teaching_foot_poses(
            pelvis_foot, foot_object, wrist, hand_base)
        object_pose = pelvis_foot @ foot_object  # Compatibility for existing axis-reference readers.
        from h1_2_wbc.models import MODEL_ID
        hand_pose = matrix_pose(relative_base)
        opened = dict(zip(names, hand_angles(self.kin.model, names, self.debug_hand_target[self.hand_slice]).tolist()))
        closed, closed_source = self.closed_fingers()
        payload.update(version=3, model=MODEL_ID, side=self.side, units='m,rad', quaternion_order='wxyz',
                       hand_frame=self.side + '_base_link', object_asset=self.cfg['object_asset'],
                       block_size_m=self.cfg['object_size_m'], wrist_in_object=matrix_pose(relative),
                       hand_in_block=dict(position=hand_pose['position_m'], quaternion=hand_pose['quaternion_wxyz']),
                       finger_targets=dict(open=opened, closed=closed), closed_finger_source=closed_source,
                       reference_frame='right_ankle_roll_link',
                       object_in_right_foot=matrix_pose(foot_object),
                       wrist_in_right_foot=matrix_pose(foot_wrist),
                       hand_in_right_foot=matrix_pose(foot_hand_base),
                       object_in_pelvis_at_save=matrix_pose(object_pose),
                       reference_image_stamp=self.recorded_object['image_stamp'])
        atomic_text(path, json.dumps(payload, indent=2, allow_nan=False) + '\n')
        self.log(f'{kind} 右脚系：物体 XYZ={foot_object[:3, 3].round(5).tolist()} m，'
                 f'手腕 XYZ={foot_wrist[:3, 3].round(5).tolist()} m，'
                 f'手基座 XYZ={foot_hand_base[:3, 3].round(5).tolist()} m')
        self.taught_pair[kind] = (payload, str(path.resolve()))
        if 'pregrasp' not in self.taught_pair or 'grasp' not in self.taught_pair:
            return f'{path}; saved relative {kind}; waiting for the other pose before activating the pair'
        pregrasp, pregrasp_path = self.taught_pair['pregrasp']
        grasp, grasp_path = self.taught_pair['grasp']
        pair = dict(grasp, pregrasp_in_object=pregrasp['wrist_in_object'],
                    source_captures=dict(pregrasp=pregrasp_path, grasp=grasp_path))
        pair_path = directory / f'pair_{self.side}_{stamp}.json'
        atomic_text(pair_path, json.dumps(pair, indent=2, allow_nan=False) + '\n')
        task.update(grasp_pose=str(pair_path.relative_to(overlay_path.parent)), grasp_poses=[],
                    grasp_object_x_retreat_m=0.0, grasp_face_approach_m=0.0, grasp_height_offset_m=0.0,
                    symmetry_candidates_deg=[0.0, 180.0], symmetry_flip_axes=['x', 'y'], outward_hand_yaw_deg=0.0,
                    grasp_hand_open_targets_rad=grasp['finger_targets']['open'],
                    grasp_hand_closed_targets_rad=grasp['finger_targets']['closed'],
                    approach_thumb_yaw=grasp['finger_targets']['open'][self.side + '_thumb_1_joint'])
        # Preserve the measured object axes when it changes from flat to upright.
        overlay.setdefault('perception', {}).setdefault('pose_tracker', {})['upright_symmetric_cuboid'] = False
        # Commit the active configuration only after the immutable capture exists.
        if overlay_path.exists():
            atomic_text(directory / f'overlay_before_{self.side}_{stamp}.yaml', overlay_path.read_text())
        atomic_text(overlay_path, yaml.safe_dump(overlay, allow_unicode=True, sort_keys=False))
        return f'{path}; active pregrasp/grasp pair={pair_path}; restart normal grasp to load'

    def closed_fingers(self):
        """Keep normal closing targets: this debug session only teaches the arm."""
        from h1_2_wbc.poses import load_grasp_pose
        from h1_2_wbc.paths import PROJECT_DIR
        from h1_2_wbc.configuration import asset_path
        from task_adapter import active_joints
        task = self.profile.task
        overrides = active_joints(task.grasp_hand_closed_targets_rad, self.side)
        source = task.grasp_pose
        if source is None:
            for candidate in task.grasp_poses:
                if isinstance(candidate, str):
                    source = candidate
                    break
                if candidate.get('enabled', True):
                    source = candidate.path
                    break
        if source is None:
            # A new object has no taught arm pose yet. Require all six hand
            # targets explicitly instead of borrowing another object's pose.
            from task_adapter import hand_joint_names
            required = set(hand_joint_names(self.side))
            if set(overrides) != required:
                raise ValueError('New object teaching requires all six explicit closed-finger targets')
            closed = {}
            source_label = 'explicit task.grasp_hand_closed_targets_rad'
        else:
            path = Path(source)
            if not path.is_absolute():
                path = PROJECT_DIR / path if (PROJECT_DIR / path).is_file() else asset_path(path)
            pose = load_grasp_pose(path, side=task.get('teaching_side', 'right'))
            closed = active_joints(pose.closed_fingers, self.side)
            source_label = str(path)
        closed.update({name: float(value) for name, value in overrides.items()})
        for name, value in closed.items():
            low, high = self.kin.model.joint(name).range
            if not np.isfinite(value) or value < low or value > high:
                raise ValueError('Invalid existing closed-finger target: ' + name)
        return closed, source_label


def request_save(kind):
    """Service client only: no Deployment, body client or actuator publisher."""
    import rclpy
    from std_srvs.srv import Trigger
    rclpy.init(args=[])
    node = rclpy.create_node('h1_2_pose_debug_save')
    try:
        client = node.create_client(Trigger, SERVICE_ROOT + '/save_' + kind)
        if not client.wait_for_service(timeout_sec=3.):
            raise RuntimeError('Pose debug is not running, or ROS domain/network does not match')
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        if not future.done():
            raise RuntimeError('Save response timed out; inspect the running debug terminal before retrying')
        response = future.result()
        if not response.success:
            raise RuntimeError(response.message)
        print(response.message)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = deploy.argument_parser()
    saves = parser.add_mutually_exclusive_group()
    saves.add_argument('--save-object', action='store_true', help='Record the current FoundationPose candidate')
    saves.add_argument('--save-observation', action='store_true', help='Save selected arm observation joints')
    saves.add_argument('--save-pregrasp', action='store_true', help='Save the object-relative pregrasp wrist pose')
    saves.add_argument('--save-grasp', action='store_true', help='Save and activate object-relative measured grasp pose')
    args = parser.parse_args()
    if args.save_object or args.save_observation or args.save_pregrasp or args.save_grasp:
        if args.execute or args.preflight or args.check:
            parser.error('Save commands cannot be combined with --execute/--preflight/--check')
        request_save('object' if args.save_object else 'observation' if args.save_observation else
                     'pregrasp' if args.save_pregrasp else 'grasp')
    else:
        deploy.main(args, PoseDebugDeployment)


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, ValueError, ImportError, OSError) as error:
        print(f'ERROR: {error}', file=sys.stderr)
        sys.exit(1)

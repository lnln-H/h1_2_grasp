"""Measured ROS snapshots and normalized Inspire commands for the shared task.

This module performs FK only. It never steps physics, initializes ROS or sends
commands. The deployment's single worker calls it outside the 50 Hz servo loop.
"""
from dataclasses import dataclass
from pathlib import Path
import tempfile

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from h1_2_wbc.configuration import load_real_grasp_config
from h1_2_wbc.joints import JOINT_NAMES
from h1_2_wbc.model_builders.scene import build_scene
from h1_2_wbc.tasks.grasp import GraspTask
from h1_2_wbc.tasks.state import TaskState


@dataclass(frozen=True)
class MeasuredSnapshot:
    time: float
    ros_time: float
    joints: np.ndarray
    velocities: np.ndarray
    hands: np.ndarray
    up: np.ndarray
    object_in_pelvis: np.ndarray | None = None
    image_joints: np.ndarray | None = None
    image_stamp: float | None = None
    contacts: tuple | None = None
    finish_requested: bool = False
    commanded_joints: np.ndarray | None = None
    camera_position_in_foot: np.ndarray | None = None


@dataclass(frozen=True)
class TaskCommand:
    stage: str
    body: np.ndarray
    active_hand: np.ndarray
    failed: bool
    reason: str
    success: bool
    verification: str
    reset_vision: bool
    request_image: bool
    vision_diagnostics: dict | None = None
    cartesian_torque: np.ndarray | None = None
    cartesian_sample_time: float | None = None


def hand_joint_names(side):
    return tuple(f'{side}_{digit}_1_joint' for digit in ('little', 'ring', 'middle', 'index')) + (
        f'{side}_thumb_2_joint', f'{side}_thumb_1_joint')


def normalized_to_angles(model, names, values):
    values = np.asarray(values, dtype=float)
    if values.shape != (len(names),) or not np.isfinite(values).all() or np.any((values < 0) | (values > 1)):
        raise ValueError('Expected finite normalized Inspire feedback in [0,1]')
    ranges = np.array([model.joint(name).range for name in names])
    return ranges[:, 1] - values * (ranges[:, 1] - ranges[:, 0])


def angles_to_normalized(model, names, values):
    values = np.asarray(values, dtype=float)
    ranges = np.array([model.joint(name).range for name in names])
    if values.shape != (len(names),) or not np.isfinite(values).all():
        raise ValueError('Expected finite hand joint targets')
    return np.clip((ranges[:, 1] - values) / (ranges[:, 1] - ranges[:, 0]), 0., 1.)


def body_transform(data, name):
    body = data.body(name)
    result = np.eye(4)
    result[:3, :3] = body.xmat.reshape(3, 3)
    result[:3, 3] = body.xpos
    return result


def cartesian_waypoint_torque(motion, settings):
    """Additional waist/active-arm torque in the anchored right-foot frame.

    The adapter model has a floating base, so mj_jacSite/mj_jacBody return the
    full floating-base Jacobian. Subtracting the right-foot motion expresses
    the error/twist in the planted-foot task frame and zeroes the base columns.
    Only the actuated torso/active-arm columns are passed to J^T wrench; the
    base and leg joints are never commanded by this term.
    """
    waypoint = getattr(motion, 'current_cartesian_waypoint', None)
    if (motion.ik_method != 'foot_cartesian' or motion.arm_goal is None
            or getattr(motion, '_clearance_route', None) is not None or waypoint is None
            or waypoint['segment'] is not motion._cartesian_segment
            or waypoint['site_name'] != 'grasp_site' or not waypoint['orientation_site']):
        return None
    from cartesian_torque import cartesian_pd_torque
    model, data = motion.model, motion.data
    site_id = model.site('grasp_site').id
    foot_id = model.body('right_ankle_roll_link').id
    site = data.site('grasp_site')
    jacp = np.zeros((3, model.nv)); jacr = np.zeros((3, model.nv))
    footp = np.zeros((3, model.nv)); footr = np.zeros((3, model.nv))
    mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
    mujoco.mj_jacBody(model, data, footp, footr, foot_id)
    r = site.xpos - data.body('right_ankle_roll_link').xpos
    skew = np.array([[0., -r[2], r[1]], [r[2], 0., -r[0]], [-r[1], r[0], 0.]])
    relative_jacobian = np.vstack((jacp - footp + skew @ footr, jacr - footr))
    dofs = model.jnt_dofadr[motion.jids[motion.ik_joints]]
    twist = relative_jacobian @ data.qvel
    added = cartesian_pd_torque(site.xpos, site.xmat.reshape(3, 3), waypoint['position'],
        waypoint['rotation'], relative_jacobian[:, dofs], twist,
        float(settings['linear_stiffness']), float(settings['angular_stiffness']),
        float(settings['linear_damping']), float(settings['angular_damping']),
        float(settings['max_joint_torque']))
    result = np.zeros(len(JOINT_NAMES))
    for index, value in zip(motion.ik_joints, added):
        name = motion.names[index]
        if name != 'torso_joint' and not name.startswith(getattr(motion, 'side', 'right') + '_'):
            raise ValueError(f'Unexpected Cartesian compensation joint: {name}')
        result[JOINT_NAMES.index(name)] = value
    return result


def foot_sole_height(model, data, side='right'):
    """Lowest point of the official foot collision mesh, along gravity-up Z."""
    geom = model.geom(f'{side}_ankle_roll_link_collision_0')
    if int(model.geom_type[geom.id]) != mujoco.mjtGeom.mjGEOM_MESH:
        raise ValueError('Sole ground reference requires the official foot collision mesh')
    mesh = int(model.geom_dataid[geom.id])
    start, count = int(model.mesh_vertadr[mesh]), int(model.mesh_vertnum[mesh])
    if count <= 0:
        raise ValueError('Foot collision mesh has no sole vertices')
    vertices = model.mesh_vert[start:start + count]
    rotation = data.geom_xmat[geom.id].reshape(3, 3)
    height = vertices @ rotation[2] + data.geom_xpos[geom.id, 2]
    if not np.isfinite(height).all():
        raise ValueError('Foot sole height is not finite')
    return float(np.min(height))


def active_joints(values, side, *, arm=False):
    """Map legacy right-side defaults once. Native captures already use physical names."""
    if side == 'right':
        return dict(values)
    return {name.replace('right_', 'left_', 1):
            -value if arm and name.startswith('right_') and name.endswith(('_roll_joint', '_yaw_joint')) else value
            for name, value in values.items()}


class RealTaskAdapter:
    """Run exactly GraspTask; only observation/command conversion lives here."""

    def __init__(self, settings, first):
        self.settings = settings
        self.side = settings.get('grasp_side', 'right')
        self.closed = False
        self.directory = tempfile.TemporaryDirectory(prefix='h1_real_task_')
        try:
            # Same profile as the visual experiment. The private FK model needs
            # a free root to express measured motion relative to the planted foot.
            # This is a coordinate adapter, not a floating-base physics simulation.
            self.config = load_real_grasp_config(settings['grasp_program'], tuning_path=settings.get('tuning_file'), side=self.side, overrides=(
                f"object_asset={settings['object_asset']}",
                'simulation.robot.floating_base=true', 'controller.standing.enabled=false',
                f"simulation.control_hz={float(settings['task_hz'])}",
            ))
            # Platform differences are configuration, not hidden adapter constants.
            self.config.controller.ik.allow_waist = bool(settings.get('allow_waist', False))
            self.config.controller.joint_speed = float(settings['max_arm_speed'])
            self.config.task.geometry_checks_enabled = bool(settings.get('geometry_checks_enabled', False))
            self.config.task.execution_obstacle_clearance = settings.get('execution_obstacle_clearance')
            self.config.task.execution_object_clearance = settings.get('execution_object_clearance')
            self.config.task.object_replanning.enabled = bool(settings.get('object_replanning_enabled', False))
            if settings.get('ik_method') is not None:
                self.config.controller.ik.method = settings['ik_method']
            self.config.task.verification_mode = settings['grasp_verification']
            self.config.task.hand_feedback_checks_enabled = bool(settings.get('hand_feedback_checks_enabled', True))
            self.config.task.motion_feedback_checks_enabled = bool(settings.get('motion_feedback_checks_enabled', True))
            self.config.task.hand_interpolation_enabled = False
            if self.config.task.finish_return_arm is None:
                self.config.task.finish_return_arm = {
                    name: float(settings['default_q'][i]) for i, name in enumerate(JOINT_NAMES)
                    if name.startswith(self.side + '_') and i >= 13}
            if self.config.controller.ik.allow_waist:
                # Finish must restore the waist as well as lower the arm.
                self.config.task.finish_return_arm['torso_joint'] = float(
                    settings['default_q'][JOINT_NAMES.index('torso_joint')])
            # Retain the existing release dwell even though the command is now
            # sent directly; it is not evidence of measured hand arrival.
            self.config.task.finish_open_seconds = max(
                float(self.config.task.finish_open_seconds), 1.0 / float(settings['max_hand_speed']))
            for index, name in enumerate(JOINT_NAMES):
                if name in self.config.controller.initial_arm:
                    self.config.controller.initial_arm[name] = float(first.joints[index])
            if self.config.task.initialize_at_target_source != 'vision':
                raise ValueError('Real task requires the shared online-vision program')
            if self.config.task.curobo_elbow_path:
                raise ValueError('Select the shared upper-body program for physical execution')
            if self.side == 'left':
                task = self.config.task
                if task.get('grasp_selection_mode') != 'rotation_only' or self.config.controller.ik.method != 'foot_cartesian':
                    raise ValueError('Left grasp requires rotation_only and foot_cartesian')
                task.grasp_side = 'left'
                # Keep joint feedback and all world/camera transforms physical.
                for key in ('vision_observation_arm', 'prepare_arm', 'vision_return_arm', 'finish_return_arm'):
                    if task.get(key):
                        task[key] = active_joints(task[key], self.side, arm=True)
                for key in ('grasp_hand_open_targets_rad', 'grasp_hand_closed_targets_rad'):
                    task[key] = active_joints(task[key], self.side)
                for shape in task.vision_observation_hand_shapes:
                    shape.joints = active_joints(shape.joints, self.side)
            scene, metadata = build_scene(self.config, self.directory.name)
            self.model = mujoco.MjModel.from_xml_path(str(scene))
            thumb_range = self.model.joint(self.side + '_thumb_2_joint').range
            self.config.task.vision_thumb_open_speed_rad_s = float(
                (thumb_range[1] - thumb_range[0]) * settings['max_hand_speed'])
            self.data = mujoco.MjData(self.model)
            self.image_data = mujoco.MjData(self.model)
            self.jids = np.array([self.model.joint(name).id for name in JOINT_NAMES])
            self.qadr = self.model.jnt_qposadr[self.jids]
            self.dofs = self.model.jnt_dofadr[self.jids]
            self.root = self.model.joint('floating_base_joint')
            self.previous_time = None
            self.previous_hands = None
            self.vision_ready_since = None
            self.foot_anchor = None
            self._write_joints(first)
            # Orient the task frame with measured gravity and anchor it to the
            # right foot, as in the existing physical deployment. A planted foot
            # remains an explicit assumption, not a contact measurement.
            up = np.asarray(first.up, dtype=float)
            if up.shape != (3,) or not np.isfinite(up).all() or np.linalg.norm(up) < 1e-8:
                raise ValueError('Invalid measured gravity direction')
            rotation, _ = Rotation.align_vectors([[0., 0., 1.]], [up / np.linalg.norm(up)])
            self.data.qpos[self.root.qposadr[0] + 3:self.root.qposadr[0] + 7] = rotation.as_quat()[[3, 0, 1, 2]]
            mujoco.mj_forward(self.model, self.data)
            # Origin is the initial right ankle's vertical projection onto its
            # sole support plane. Keep gravity-up axes, rather than tilting the
            # task frame with the ankle. The ankle itself remains above Z=0.
            self.ground_height_before_alignment = foot_sole_height(self.model, self.data)
            foot = body_transform(self.data, 'right_ankle_roll_link')
            self.task_origin_in_scene = np.r_[foot[:2, 3], self.ground_height_before_alignment]
            translation = -self.task_origin_in_scene
            address = self.root.qposadr[0]
            self.model.qpos0[address:address + 3] += translation
            self.data.qpos[address:address + 3] += translation
            # Ground height was already defined physically in this adapter.
            # Rebase the other scene geometry horizontally too, so the table
            # and default object cannot shift relative to the robot in XY.
            horizontal = np.r_[translation[:2], 0.]
            self.model.body_pos[self.model.body('table').id] += horizontal
            object_address = self.model.joint('object_free').qposadr[0]
            self.model.qpos0[object_address:object_address + 3] += horizontal
            self.data.qpos[object_address:object_address + 3] += horizontal
            mujoco.mj_forward(self.model, self.data)
            self.foot_anchor = body_transform(self.data, 'right_ankle_roll_link')
            pelvis = body_transform(self.data, 'pelvis')
            eye = settings['hand_eye']
            self.config.perception.hand_eye.reference_body = eye['reference_body']
            self.config.perception.hand_eye.translation = list(eye['translation'])
            optical = Rotation.from_quat(np.asarray(eye['quaternion_wxyz'])[[1, 2, 3, 0]]).as_matrix()
            self.config.perception.hand_eye.quaternion_wxyz = Rotation.from_matrix(
                optical @ np.diag([1., -1., -1.])).as_quat()[[3, 0, 1, 2]].tolist()
            self.config.task.vision_camera_position = (
                pelvis[:3, 3] + pelvis[:3, :3] @ settings['observation_camera_position_pelvis']).tolist()
            if settings.get('observation_camera_quaternion_wxyz') is not None:
                camera = Rotation.from_quat(np.asarray(settings['observation_camera_quaternion_wxyz'])[[1, 2, 3, 0]])
                self.config.task.vision_camera_rotation = (
                    pelvis[:3, :3] @ camera.as_matrix() @ np.diag([1., -1., -1.])).tolist()
                self.config.task.vision_camera_look_at = None
            else:
                self.config.task.vision_camera_look_at = (
                    pelvis[:3, 3] + pelvis[:3, :3] @ settings['observation_look_at_pelvis']).tolist()
            self.task = GraspTask(self.model, metadata, self.config)
            self.task.compact_log = True
            ik = self.task.motion.ik
            bridge_indices = [JOINT_NAMES.index(name) for name in ik.solver.joint_names]
            # Ranking only: account for the limits used by the existing bridge
            # command clip, without modifying the solver or rejecting a result.
            ik.ranking_low = np.maximum(ik.solver.low, settings['lower'][bridge_indices])
            ik.ranking_high = np.minimum(ik.solver.high, settings['upper'][bridge_indices])
            self.task.motion.ik.execute_unconverged = bool(settings.get('execute_unconverged_ik', False))
            self.task.motion.ik.accept_unconverged_cartesian = self.task.motion.ik.execute_unconverged
            state = self._observation(first)
            self.task.motion.update(state)
            self.task.motion.hold_current()
            self.task.reset(state)
        except BaseException:
            self.directory.cleanup()
            raise

    def _write_joints(self, snapshot):
        q = np.asarray(snapshot.joints, dtype=float)
        dq = np.asarray(snapshot.velocities, dtype=float)
        if q.shape != (27,) or dq.shape != (27,) or not np.isfinite(np.r_[q, dq]).all():
            raise ValueError('Invalid measured body state')
        self.data.qpos[:] = self.model.qpos0
        self.data.qvel[:] = 0
        self.data.qpos[self.qadr] = q
        self.data.qvel[self.dofs] = dq
        for side, values in zip(('right', 'left'), (snapshot.hands[:6], snapshot.hands[6:])):
            names = hand_joint_names(side)
            angles = normalized_to_angles(self.model, names, values)
            for name, value in zip(names, angles):
                self.data.qpos[self.model.joint(name).qposadr[0]] = value
        # Official Inspire model joint coupling, shared with the FK model.
        for i in range(self.model.neq):
            if self.model.eq_type[i] == mujoco.mjtEq.mjEQ_JOINT:
                a, b = self.model.eq_obj1id[i], self.model.eq_obj2id[i]
                if b >= 0:
                    qb = self.data.qpos[self.model.jnt_qposadr[b]]
                    self.data.qpos[self.model.jnt_qposadr[a]] = np.polynomial.polynomial.polyval(qb, self.model.eq_data[i, :5])
        mujoco.mj_forward(self.model, self.data)

    def _observation(self, snapshot):
        self._write_joints(snapshot)
        # Recover current pelvis from the anchored right foot and measured FK.
        pelvis_foot = np.linalg.inv(body_transform(self.data, 'pelvis')) @ body_transform(
            self.data, 'right_ankle_roll_link')
        pelvis = self.foot_anchor @ np.linalg.inv(pelvis_foot)
        address = self.root.qposadr[0]
        self.data.qpos[address:address + 3] = pelvis[:3, 3]
        self.data.qpos[address + 3:address + 7] = Rotation.from_matrix(pelvis[:3, :3]).as_quat()[[3, 0, 1, 2]]
        mujoco.mj_forward(self.model, self.data)
        names = self.task.motion.names
        indices = self.task.motion.all_hand
        hand_names = tuple(names[i] for i in indices)
        hands = self.data.qpos[self.task.motion.qadr[indices]].copy()
        dt = None if self.previous_time is None else snapshot.time - self.previous_time
        velocity = np.zeros_like(hands) if dt is None or dt <= 0 else (hands - self.previous_hands) / dt
        self.previous_time, self.previous_hands = snapshot.time, hands.copy()
        for i, value in zip(indices, velocity):
            self.data.qvel[self.model.jnt_dofadr[self.task.motion.jids[i]]] = value
        matrix = None
        if snapshot.object_in_pelvis is not None:
            # Vision is pelvis-local at exposure time. Only the scene adapter
            # maps it to task_ground, retaining the image-time base pose when
            # leg joints change before this worker runs.
            image_q = np.asarray(snapshot.image_joints, dtype=float)
            if image_q.shape != (27,) or not np.isfinite(image_q).all():
                raise ValueError('Pelvis-frame object requires image-time measured joints')
            self.image_data.qpos[:] = self.model.qpos0
            self.image_data.qpos[self.qadr] = image_q
            mujoco.mj_forward(self.model, self.image_data)
            pelvis_foot_image = np.linalg.inv(body_transform(self.image_data, 'pelvis')) @ body_transform(
                self.image_data, 'right_ankle_roll_link')
            task_pelvis_image = self.foot_anchor @ np.linalg.inv(pelvis_foot_image)
            matrix = task_pelvis_image @ snapshot.object_in_pelvis
        position = None if matrix is None else matrix[:3, 3].copy()
        self.image_camera_position = (None if snapshot.camera_position_in_foot is None else
                                      (self.foot_anchor @ np.r_[snapshot.camera_position_in_foot, 1.])[:3])
        quaternion = None if matrix is None else Rotation.from_matrix(matrix[:3, :3]).as_quat()[[3, 0, 1, 2]]
        return TaskState(
            time=snapshot.time, qpos=self.data.qpos.copy(), qvel=self.data.qvel.copy(),
            joint_position=snapshot.joints.copy(), joint_velocity=snapshot.velocities.copy(),
            hand_position=hands, hand_velocity=velocity, robot_joint_names=tuple(JOINT_NAMES),
            hand_joint_names=hand_names, object_position=position, object_quaternion=quaternion,
            switch_angle=None, switch_on=None, contacts=tuple(snapshot.contacts or ()),
            contact_feedback_available=snapshot.contacts is not None, opposing_contacts=False,
            object_pose_trusted=False,
            object_observation=None, switch_observation=None, rgb=None, depth=None,
            torque=np.zeros(self.model.nu), physics_steps=0, control_steps=0,
        )

    def step(self, snapshot):
        from dataclasses import replace
        state = self._observation(snapshot)
        self.task.motion.update(state)
        if snapshot.commanded_joints is not None:
            commands = np.asarray(snapshot.commanded_joints)
            if commands.shape != (len(JOINT_NAMES),) or not np.isfinite(commands).all():
                raise ValueError('Invalid outgoing joint command snapshot')
            self.task.motion.commanded_robot_positions = dict(zip(JOINT_NAMES, commands))
            if 'lower' in self.settings and 'upper' in self.settings:
                self.task.motion.robot_command_limits = dict(zip(
                    JOINT_NAMES, zip(self.settings['lower'], self.settings['upper'])))
        if snapshot.finish_requested and not self.task.stage.startswith('FINISH_'):
            self.task.begin_finish(state)
        requested, _ = self.task.camera_request(state)
        pose_diagnostics = {
            'task_requested_object': requested == 'object',
            'snapshot_has_pose': state.object_position is not None,
            'image_stamp': snapshot.image_stamp,
            'task_ready_since': self.vision_ready_since,
        }
        if requested == 'object':
            if self.vision_ready_since is None:
                self.vision_ready_since = snapshot.ros_time
            pose_diagnostics['task_ready_since'] = self.vision_ready_since
            if state.object_position is None:
                pose_diagnostics['reason'] = '等待PC3提供本轮可接受的位姿'
            elif snapshot.image_stamp is None:
                pose_diagnostics['reason'] = '位姿缺少图像时间戳'
            elif snapshot.image_stamp < self.vision_ready_since:
                pose_diagnostics['reason'] = '位姿图像早于任务开始请求，等待更新帧'
            else:
                pose_diagnostics['reason'] = '本次快照已提供给共同任务'
            if (state.object_position is not None and snapshot.image_stamp is not None
                    and snapshot.image_stamp >= self.vision_ready_since):
                state = replace(state, object_pose_trusted=True, object_observation={
                    'position': state.object_position, 'quaternion': state.object_quaternion,
                    'yaw_rad': float(Rotation.from_quat(state.object_quaternion[[1, 2, 3, 0]]).as_euler('xyz')[2]),
                    'source': 'foundationpose',
                    'frame': 'task_ground',
                    'camera_position': self.image_camera_position,
                    'reported_position': state.object_position.copy(),
                    'reported_quaternion': state.object_quaternion.copy(),
                    'reported_frame': 'task_ground',
                })
        else:
            pose_diagnostics['reason'] = '共同任务尚未请求物体位姿（等待观察姿态或延时）'
            self.vision_ready_since = None
        action = self.task.act(state)
        # Map by joint name, never by the model's arbitrary actuator order.
        targets = dict(zip((self.task.motion.names[i] for i in self.task.motion.robot), action['joint_position']))
        targets.update(zip((self.task.motion.names[i] for i in self.task.motion.all_hand), action['hand_position']))
        active = hand_joint_names(self.side)
        hand = angles_to_normalized(self.model, active, [targets[name] for name in active])
        reset = self.task.reset_pose_tracker_requested
        self.task.reset_pose_tracker_requested = False
        if reset:
            self.vision_ready_since = None
        request_image = self.task.camera_request(state)[0] == 'object'
        compensation = self.settings.get('cartesian_compensation', {})
        extra = None
        if (compensation.get('enabled', False) and not self.task.finished
                and not self.task.stage.startswith('FINISH_')):
            extra = cartesian_waypoint_torque(self.task.motion, compensation)
        body = np.array([targets[name] for name in JOINT_NAMES])
        if self.side == 'left':
            previous = snapshot.commanded_joints if snapshot.commanded_joints is not None else snapshot.joints
            body[20:] = previous[20:]
        return TaskCommand(
            self.task.stage, body, hand,
            self.task.finished and not self.task.success and self.task.stage != 'FINISH_DONE', self.task.reason,
            self.task.success, self.task.verification_status, reset, request_image,
            ({**dict(getattr(self.task, 'vision_observation_diagnostics', {})),
              'task_pose': pose_diagnostics}
             if self.task.stage == 'VISION_OBSERVE' else None),
            extra, snapshot.time if extra is not None else None,
        )

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            self.task.close()
        finally:
            self.directory.cleanup()


def task_update(adapter, settings, snapshot):
    """Worker entry: initialization and IK stay outside the servo thread."""
    created = adapter is None
    if created:
        adapter = RealTaskAdapter(settings, snapshot)
    try:
        return adapter, adapter.step(snapshot)
    except BaseException:
        if created or settings.get('runtime_error_policy') != 'hold_last':
            adapter.close()
        raise

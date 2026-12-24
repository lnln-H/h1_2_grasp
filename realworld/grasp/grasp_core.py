"""Offline kinematics/configuration for physical H1-2 standing manipulation.

No ROS initialization, publication, physics stepping, or GPU vision in here.
The caller adds the existing newton_h1_2_scene/src directory to sys.path.
"""
from __future__ import annotations

import hashlib
import os
import re
from pathlib import Path

import mujoco
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from h1_2_wbc.control.lower_body_policy import LowerBodyPolicy
from h1_2_wbc.configuration import load_real_grasp_tuning
from h1_2_wbc.joints import JOINT_NAMES
from h1_2_wbc.models import robot_spec
from h1_2_wbc.objects import load_object
from h1_2_wbc.transforms import finite_vector as vector, pose_matrix


def rotation_wxyz(value):
    q = vector(value, 4, 'quaternion_wxyz')
    if np.linalg.norm(q) < 1e-8:
        raise ValueError('Zero quaternion')
    return Rotation.from_quat(q[[1, 2, 3, 0]]).as_matrix()


def transform(rotation, position):
    return pose_matrix(rotation, vector(position, 3, 'translation'))


def hand_target(value):
    result = vector(value, 6, 'Inspire target')
    if np.any((result < 0) | (result > 1)):
        raise ValueError('Inspire values must be in [0,1]')
    return result


def bridge_name(name):
    return 'WAIST_YAW' if name == 'torso_joint' else name.removesuffix('_joint').upper()


def load_settings(path, sim_root, policy_path=None):
    path, sim_root = Path(path).resolve(), Path(sim_root).resolve()
    cfg = yaml.safe_load(path.read_text())
    if cfg.get('task_type', 'grasp') != 'grasp':
        raise ValueError('This controller requires a grasp task')
    if not isinstance(cfg.get('grasp_program'), str) or not cfg['grasp_program']:
        raise ValueError('grasp_program must select the shared grasp profile')
    cfg['tuning_file'] = str((path.parent / cfg.get('tuning_file', 'tuning.yaml')).resolve())
    tuning = load_real_grasp_tuning(cfg['grasp_program'], cfg['object_asset'], cfg['tuning_file'], side=cfg.get('grasp_side', 'right'))
    duplicates = set(cfg) & set(tuning)
    if duplicates:
        raise ValueError('Move duplicated tuning keys to realworld/grasp/tuning.yaml: '
                         + ', '.join(sorted(duplicates)))
    cfg.update(tuning)
    cfg.setdefault('foundationpose_observe_mode', 'restart')
    if cfg['foundationpose_observe_mode'] not in ('restart', 'continuous'):
        raise ValueError('foundationpose_observe_mode must be restart or continuous')
    cfg.setdefault('grasp_side', 'right')
    if cfg['grasp_side'] not in ('left', 'right'):
        raise ValueError('Invalid grasp_side')
    camera = os.environ.get('H1_OBSERVATION_CAMERA', cfg.get('observation_camera', 'right'))
    if camera not in ('right', 'head'):
        raise ValueError('H1_OBSERVATION_CAMERA or observation_camera must be right or head')
    if camera == 'head':
        calibration_file = os.environ.get('H1_HEAD_CAMERA_CALIBRATION')
        if calibration_file:
            eye = yaml.safe_load(Path(calibration_file).expanduser().read_text())
        else:
            # Assume the robot model camera_link is the RealSense head_link.
            # Device 337122072003: factory head_link -> color_frame TF.
            mount = Rotation.from_euler('y', 0.8859291283123216)
            color = Rotation.from_quat([0.0006597930332645771, -0.00026204861933365464,
                                        0.004543691873550415, 0.99998939037323])
            optical = Rotation.from_quat([-0.5, 0.5, -0.5, 0.5])
            color_offset = np.array([-0.00020862884412053972, 0.01491854153573513,
                                     0.000011042822734452784])
            eye = {'reference_body': 'torso_link', 'camera_frame': 'head_color_optical_frame',
                   'translation': (np.array([0.11109, 0.01750, 0.68789]) + mount.apply(color_offset)).tolist(),
                   'quaternion_wxyz': (mount * color * optical).as_quat()[[3, 0, 1, 2]].tolist()}
        if (not isinstance(eye, dict) or eye.get('reference_body') != 'torso_link'
                or eye.get('camera_frame') != 'head_color_optical_frame'
                or eye.get('translation') is None or eye.get('quaternion_wxyz') is None):
            raise ValueError('Head calibration must specify torso_link and head_color_optical_frame')
        cfg['hand_eye'] = eye
        calibration(cfg)
        cfg['auto_prompt_image_topic'] = '/camera/head/color/image_raw'
        cfg['auto_prompt_depth_topic'] = '/camera/head/aligned_depth_to_color/image_raw'
        cfg['auto_prompt_info_topic'] = '/camera/head/color/camera_info'
    cfg['observation_camera'] = camera
    prompt_mode = os.environ.get('H1_PROMPT_MODE', 'config')
    if prompt_mode not in ('config', 'auto', 'manual'):
        raise ValueError('H1_PROMPT_MODE must be config, auto, or manual')
    if prompt_mode != 'config':
        cfg['auto_prompt_enabled'] = prompt_mode == 'auto'
    if cfg.get('grasp_verification') not in ('attempt_only', 'contact_and_lift'):
        raise ValueError('grasp_verification must be attempt_only or contact_and_lift')
    obj = load_object(cfg['object_asset'])
    if 'object_size_m' in cfg:
        obj.require_size(cfg['object_size_m'], 'object_size_m')
    if 'auto_prompt_mesh' in cfg and Path(cfg['auto_prompt_mesh']).resolve() != obj.mesh_path:
        raise ValueError('auto_prompt_mesh must be derived from object_asset')
    cfg['object_size_m'] = list(obj.size_m)
    cfg['auto_prompt_mesh'] = str(obj.mesh_path)
    tracker_mesh_dir = os.environ.get('H1_TRACKER_MESH_DIR')
    if tracker_mesh_dir:
        cfg['tracker_mesh_path'] = str(Path(tracker_mesh_dir).expanduser() / obj.mesh_path.name)
    else:
        # The tracker resolves this path against its own scene root, which may
        # be on a different computer from the controller.
        cfg['tracker_mesh_path'] = obj.mesh_path.relative_to(sim_root).as_posix()
    if policy_path:
        if str(policy_path).isdigit():
            policy_path = sim_root.parent / f'h1_2_policy_{policy_path}_nominal' / f'policy_model_{policy_path}.onnx'
        policy_path = Path(policy_path).expanduser()
        cfg['policy'] = str(policy_path)
        cfg['policy_config'] = str(policy_path.with_suffix('.yaml'))
    for key in ('policy', 'policy_config'):
        cfg[key] = str((sim_root / cfg[key]).resolve())
    if cfg.get('auto_prompt_enabled', False):
        mesh = (sim_root / cfg['auto_prompt_mesh']).resolve()
        if not mesh.is_file():
            raise ValueError(f'Auto-prompt object mesh does not exist: {mesh}')
        cfg['auto_prompt_mesh'] = str(mesh)
    bridge_workspace = os.environ.get('H1_BRIDGE_WORKSPACE')
    bridge_params = os.environ.get('H1_BRIDGE_PARAMS')
    cfg['bridge_params'] = str(Path(bridge_params).expanduser().resolve() if bridge_params else
                               (Path(bridge_workspace) / 'src/humanoid_bridge/robot_bridge/params/H1_2_config.yaml').resolve()
                               if bridge_workspace else (path.parent / cfg['bridge_params']).resolve())
    params = yaml.safe_load(Path(cfg['bridge_params']).read_text())['robot_bridge']['ros__parameters']
    if params['num_joint'] != 27 or params['joint_names'] != [bridge_name(n) for n in JOINT_NAMES]:
        raise ValueError('Bridge joint order differs from the policy 27-joint order')
    if params['torque_control']:
        raise ValueError('This deployment requires torque_control=false')
    cfg['bridge_duration'] = float(params['duration'])
    cfg['lower'] = np.array([params[n]['q_min'] for n in params['joint_names']])
    cfg['upper'] = np.array([params[n]['q_max'] for n in params['joint_names']])
    cfg['motor_torque_limits'] = vector([params[n]['tau_limit'] for n in params['joint_names']], 27, 'motor torque limits')
    if np.any(cfg['motor_torque_limits'] <= 0):
        raise ValueError('Motor torque limits must be positive')
    compensation = cfg.get('cartesian_compensation', {'enabled': False})
    if not isinstance(compensation, dict) or not isinstance(compensation.get('enabled', False), bool):
        raise ValueError('cartesian_compensation.enabled must be boolean')
    if compensation.get('enabled', False):
        for key in ('linear_stiffness', 'angular_stiffness', 'linear_damping', 'angular_damping',
                    'max_joint_torque', 'max_sample_age_sec'):
            value = float(compensation[key])
            if not np.isfinite(value) or value < 0 or (key.startswith('max_') and value == 0):
                raise ValueError(f'Invalid Cartesian compensation {key}')
    if float(cfg['control_hz']) != 50:
        raise ValueError('The existing standing policy requires exactly 50 Hz')
    for name in ('task_hz', 'startup_timeout',
                 'sync_tolerance', 'service_timeout', 'vision_max_age_sec',
                 'max_arm_speed', 'max_hand_speed'):
        value = float(cfg[name])
        if not np.isfinite(value) or value <= 0:
            raise ValueError(f'{name} must be positive and finite')
        cfg[name] = value
    if cfg['task_hz'] > cfg['control_hz']:
        raise ValueError('task_hz must not exceed control_hz')
    cfg['camera_stamp_offset_sec'] = float(cfg.get('camera_stamp_offset_sec', 0.0))
    if not np.isfinite(cfg['camera_stamp_offset_sec']):
        raise ValueError('camera_stamp_offset_sec must be finite')
    for name in ('observation_camera_position_pelvis', 'observation_look_at_pelvis'):
        cfg[name] = vector(cfg[name], 3, name)
    if cfg.get('observation_camera_quaternion_wxyz') is not None:
        quat = vector(cfg['observation_camera_quaternion_wxyz'], 4, 'observation_camera_quaternion_wxyz')
        if not np.isclose(np.linalg.norm(quat), 1.0, atol=1e-3):
            raise ValueError('observation_camera_quaternion_wxyz must be normalized')
        cfg['observation_camera_quaternion_wxyz'] = quat
    profile_data = yaml.safe_load(Path(cfg['policy_config']).read_text())
    expected = profile_data.get('binding', {}).get('artifact_sha256')
    if not expected or hashlib.sha256(Path(cfg['policy']).read_bytes()).hexdigest() != expected:
        raise ValueError('Policy/config SHA256 binding mismatch or missing')
    profile = profile_data['profile']
    if profile['schema_version'] != 1 or profile['task_id'] != 'Unitree-H1_2-Walking-Asymmetric-Balance':
        raise ValueError('Unsupported bound policy profile')
    def match(mapping, name):
        values = [v for pattern, v in mapping.items() if re.fullmatch(pattern, name)]
        if len(values) != 1:
            raise ValueError(f'Expected exactly one bound parameter for {name}')
        return values[0]
    control = profile['control']
    cfg['default_q'] = vector([match(control['default_joint_pos'], n) for n in JOINT_NAMES], 27, 'bound defaults')
    gains = [match(control['gains'], n) for n in JOINT_NAMES]
    cfg['kp'] = vector([g['kp'] for g in gains], 27, 'bound kp')
    cfg['kd'] = vector([g['kd'] for g in gains], 27, 'bound kd')
    check_body_target(cfg, cfg['default_q'])
    if np.any(cfg['kp'] < 0) or np.any(cfg['kd'] < 0):
        raise ValueError('Negative bound gains')
    arm_pd = cfg['arm_pd']
    for index, name in enumerate(JOINT_NAMES[13:], start=13):
        group = 'wrist' if '_wrist_' in name else 'shoulder_elbow'
        if group == 'shoulder_elbow' and '_shoulder_' not in name and '_elbow_' not in name:
            raise ValueError(f'Unrecognized arm joint: {name}')
        kp = float(arm_pd[group]['kp'])
        kd = float(arm_pd[group]['kd'])
        if not np.isfinite([kp, kd]).all() or kp < 0 or kd <= 0:
            raise ValueError(f'Invalid arm PD gains for {group}')
        if not (params['upper_limbs_kp_min'] <= kp <= params['upper_limbs_kp_max']
                and params['upper_limbs_kd_min'] <= kd <= params['upper_limbs_kd_max']):
            raise ValueError(f'Arm PD gains for {group} exceed bridge limits')
        cfg['kp'][index], cfg['kd'][index] = kp, kd
    if not np.isclose(profile['simulation']['physics_dt'] * profile['simulation']['decimation'], 0.02):
        raise ValueError('Bound policy timestep is not 50 Hz')
    cfg['remote_topic'] = profile['deployment']['remote_topic']
    cfg['max_yaw'] = float(profile['deployment']['teleop']['max_yaw'])
    cfg['status_period'] = float(profile['deployment'].get('status_period', 1.0))
    low = vector(cfg['object_workspace']['lower'], 3, 'workspace.lower')
    high = vector(cfg['object_workspace']['upper'], 3, 'workspace.upper')
    if np.any(low >= high):
        raise ValueError('Invalid object workspace')
    return cfg


def calibration(cfg):
    eye = cfg['hand_eye']
    if not eye['camera_frame'] or eye['translation'] is None or eye['quaternion_wxyz'] is None:
        raise ValueError('Real hand-eye calibration is pending: fill hand_eye.camera_frame, '
                         'translation, quaternion_wxyz in config.yaml; simulation values are not valid')
    return transform(rotation_wxyz(eye['quaternion_wxyz']), eye['translation'])


def bounded_step(previous, goal, speed, dt):
    return previous + np.clip(np.asarray(goal) - previous, -speed * dt, speed * dt)


def check_hand_target(value, size):
    """Validate outgoing normalized Inspire targets without changing feedback."""
    target = vector(value, size, 'hand target')
    if np.any((target < 0.0) | (target > 1.0)):
        raise ValueError('Hand target is outside [0,1]')
    return target


def check_body_target(cfg, q):
    q = vector(q, 27, 'body target')
    if np.any(q < cfg['lower']) or np.any(q > cfg['upper']):
        raise ValueError('Body target exceeds bridge joint limits')
    return q


def clip_body_target(cfg, q):
    """Saturate finite outgoing commands, never rewrite measured feedback."""
    q = vector(q, 27, 'body target')
    lower = vector(cfg['lower'], 27, 'bridge lower limits')
    upper = vector(cfg['upper'], 27, 'bridge upper limits')
    if np.any(lower > upper):
        raise ValueError('Invalid bridge joint limits')
    return np.clip(q, lower, upper)


class Kinematics:
    """Measured FK, camera transforms and gravity; task IK belongs to GraspTask."""
    def __init__(self, cfg):
        self.cfg = cfg
        spec = robot_spec()
        spec.body(cfg.get('grasp_side', 'right') + '_palm_force_sensor').add_site(name='real_grasp_site', pos=[0, 0, 0])
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.jids = np.array([self.model.joint(n).id for n in JOINT_NAMES])
        self.qadr = self.model.jnt_qposadr[self.jids]
        self.dofs = self.model.jnt_dofadr[self.jids]
        self.site = self.model.site('real_grasp_site').id
        self.reference = self.model.body(cfg['hand_eye']['reference_body']).id
        self.right_foot = self.model.body('right_ankle_roll_link').id
        self.hand_motors = {}
        for side in ('right', 'left'):
            names = [f'{side}_{finger}_1_joint' for finger in ('little', 'ring', 'middle', 'index')]
            names += [f'{side}_thumb_2_joint', f'{side}_thumb_1_joint']
            self.hand_motors[side] = [self.model.joint(n).id for n in names]

    def update(self, q, hands=None):
        self.data.qpos[:] = self.model.qpos0
        self.data.qpos[:3] = 0
        self.data.qpos[3:7] = [1, 0, 0, 0]  # pelvis-local planning, no simulated base pose
        self.data.qpos[self.qadr] = vector(q, 27, 'measured joints')
        if hands is not None:
            for side, normalized in zip(('right', 'left'), (hands[:6], hands[6:])):
                for jid, value in zip(self.hand_motors[side], normalized):
                    low, high = self.model.jnt_range[jid]
                    self.data.qpos[self.model.jnt_qposadr[jid]] = high - value * (high - low)
        # Respect the existing official hand mimic relations in the kinematic model.
        for i in range(self.model.neq):
            if self.model.eq_type[i] == mujoco.mjtEq.mjEQ_JOINT:
                a, b = self.model.eq_obj1id[i], self.model.eq_obj2id[i]
                if b >= 0:
                    q_b = self.data.qpos[self.model.jnt_qposadr[b]]
                    self.data.qpos[self.model.jnt_qposadr[a]] = np.polynomial.polynomial.polyval(
                        q_b, self.model.eq_data[i, :5])
        mujoco.mj_forward(self.model, self.data)
        return self.data.qpos.copy()

    def camera_object(self, q, camera_position, camera_quaternion, hands=None):
        """T_pelvis_object = T_pelvis_hand @ T_hand_optical @ T_optical_object."""
        self.update(q, hands)
        ref = transform(self.data.xmat[self.reference].reshape(3, 3), self.data.xpos[self.reference])
        camera = transform(rotation_wxyz(camera_quaternion), camera_position)
        return ref @ calibration(self.cfg) @ camera

    def pelvis_foot(self, q, hands=None):
        """Measured FK transform from right-ankle frame to pelvis frame."""
        self.update(q, hands)
        return transform(self.data.xmat[self.right_foot].reshape(3, 3),
                         self.data.xpos[self.right_foot])



    def measured_wrist(self):
        return transform(self.data.site_xmat[self.site].reshape(3, 3), self.data.site_xpos[self.site])

    def gravity_torque(self):
        # qfrc_bias with qvel=0 is model-based gravity compensation, not a contact model.
        self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)
        tau = np.zeros(27)
        tau[13:] = self.data.qfrc_bias[self.dofs[13:]]
        return tau


def make_policy(cfg):
    # The generic adapter permits the slow ONNX reference backend; physical control does not.
    import onnxruntime  # noqa: F401
    policy = LowerBodyPolicy(cfg['policy'])
    if not hasattr(policy, 'session'):
        raise RuntimeError('Physical deployment requires ONNX Runtime')
    vector(np.fromstring(policy.metadata['default_joint_pos'], sep=','), 27, 'policy nominal joints')
    for key in ('joint_stiffness', 'joint_damping'):
        values = vector(np.fromstring(policy.metadata[key], sep=','), 27, key)
        if np.any(values < 0) or np.any(values > 5000):
            raise ValueError(f'Invalid policy gains: {key}')
    if not np.allclose(policy.nominal_leg_position, cfg['default_q'][:12]):
        raise ValueError('Bound profile nominal legs disagree with the ONNX adapter')
    return policy

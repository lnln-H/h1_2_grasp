"""Offline kinematics/configuration for physical H1-2 standing manipulation.

No ROS initialization, publication, physics stepping, or GPU vision in here.
The caller adds the existing newton_h1_2_scene/src directory to sys.path.
"""
from __future__ import annotations

import hashlib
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


def load_settings(path, sim_root):
    path, sim_root = Path(path).resolve(), Path(sim_root).resolve()
    cfg = yaml.safe_load(path.read_text())
    if not isinstance(cfg.get('grasp_program'), str) or not cfg['grasp_program']:
        raise ValueError('grasp_program must select the shared grasp profile')
    cfg['tuning_file'] = str((path.parent / cfg.get('tuning_file', 'tuning.yaml')).resolve())
    tuning = load_real_grasp_tuning(cfg['grasp_program'], cfg['object_asset'], cfg['tuning_file'])
    duplicates = set(cfg) & set(tuning)
    if duplicates:
        raise ValueError('Move duplicated tuning keys to realworld/grasp/tuning.yaml: '
                         + ', '.join(sorted(duplicates)))
    cfg.update(tuning)
    if cfg.get('grasp_verification') not in ('attempt_only', 'contact_and_lift'):
        raise ValueError('grasp_verification must be attempt_only or contact_and_lift')
    obj = load_object(cfg['object_asset'])
    if 'object_size_m' in cfg:
        obj.require_size(cfg['object_size_m'], 'object_size_m')
    if 'auto_prompt_mesh' in cfg and Path(cfg['auto_prompt_mesh']).resolve() != obj.mesh_path:
        raise ValueError('auto_prompt_mesh must be derived from object_asset')
    cfg['object_size_m'] = list(obj.size_m)
    cfg['auto_prompt_mesh'] = str(obj.mesh_path)
    for key in ('policy', 'policy_config'):
        cfg[key] = str((sim_root / cfg[key]).resolve())
    if cfg.get('auto_prompt_enabled', False):
        mesh = (sim_root / cfg['auto_prompt_mesh']).resolve()
        if not mesh.is_file():
            raise ValueError(f'Auto-prompt object mesh does not exist: {mesh}')
        cfg['auto_prompt_mesh'] = str(mesh)
    cfg['bridge_params'] = str((path.parent / cfg['bridge_params']).resolve())
    params = yaml.safe_load(Path(cfg['bridge_params']).read_text())['robot_bridge']['ros__parameters']
    if params['num_joint'] != 27 or params['joint_names'] != [bridge_name(n) for n in JOINT_NAMES]:
        raise ValueError('Bridge joint order differs from the policy 27-joint order')
    if params['torque_control']:
        raise ValueError('This deployment requires torque_control=false')
    cfg['bridge_duration'] = float(params['duration'])
    cfg['lower'] = np.array([params[n]['q_min'] for n in params['joint_names']])
    cfg['upper'] = np.array([params[n]['q_max'] for n in params['joint_names']])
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
        spec.body('right_palm_force_sensor').add_site(name='real_grasp_site', pos=[0, 0, 0])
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

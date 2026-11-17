"""50 Hz H1_2 lower-body adapter; numpy + onnxruntime (or onnx for offline checks)."""
from pathlib import Path

import numpy as np

from h1_2_wbc.paths import ASSET_DIR

JOINT_NAMES = tuple("""
    left_hip_yaw_joint left_hip_pitch_joint left_hip_roll_joint
    left_knee_joint left_ankle_pitch_joint left_ankle_roll_joint
    right_hip_yaw_joint right_hip_pitch_joint right_hip_roll_joint
    right_knee_joint right_ankle_pitch_joint right_ankle_roll_joint
    torso_joint
    left_shoulder_pitch_joint left_shoulder_roll_joint left_shoulder_yaw_joint left_elbow_joint
    left_wrist_roll_joint left_wrist_pitch_joint left_wrist_yaw_joint
    right_shoulder_pitch_joint right_shoulder_roll_joint right_shoulder_yaw_joint right_elbow_joint
    right_wrist_roll_joint right_wrist_pitch_joint right_wrist_yaw_joint
""".split())
# Fixed deployment nominal, intentionally overrides randomized ONNX default_joint_pos.
NOMINAL = np.array([0.0, -0.40, 0.0, 0.70, -0.45, 0.0] * 2, dtype=np.float32)


def gravity(quat_wxyz):
    q = np.asarray(quat_wxyz, dtype=np.float32).reshape(4)
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or norm < 1e-9:
        raise ValueError('Invalid IMU quaternion')
    w, x, y, z = q / norm
    return np.array([2*(w*y-x*z), -2*(y*z+w*x), -(1-2*(x*x+y*y))], dtype=np.float32)


class LowerBodyPolicy:
    dt = 0.02
    observation_size = 354
    joint_names = JOINT_NAMES
    action_joint_names = JOINT_NAMES[:12]
    nominal_leg_position = NOMINAL

    def __init__(self, model_path=None):
        path = Path(model_path or ASSET_DIR / 'standing/policy.onnx').expanduser()
        if not path.is_file():
            raise FileNotFoundError(f'Lower-body ONNX policy not found: {path}')
        try:
            import onnxruntime as ort
            options = ort.SessionOptions()
            options.intra_op_num_threads = 1
            self.session = ort.InferenceSession(str(path), sess_options=options, providers=['CPUExecutionProvider'])
            self.metadata = self.session.get_modelmeta().custom_metadata_map
            self.input_name = self.session.get_inputs()[0].name
            self.output_name = self.session.get_outputs()[0].name
            self._run = lambda obs: self.session.run([self.output_name], {self.input_name: obs})[0]
        except ModuleNotFoundError:
            try:
                import onnx
            except ModuleNotFoundError as error:
                raise ModuleNotFoundError('Standing control requires onnxruntime or onnx') from error
            from onnx.reference import ReferenceEvaluator
            model = onnx.load(path)
            self.metadata = {p.key:p.value for p in model.metadata_props}
            evaluator = ReferenceEvaluator(model)
            self._run = lambda obs: evaluator.run([model.graph.output[0].name], {model.graph.input[0].name:obs})[0]
        if self.metadata['action_joint_names'].split(',') != list(self.action_joint_names):
            raise ValueError('Unexpected action joint order')
        if self.metadata['joint_names'].split(',') != list(self.joint_names):
            raise ValueError('Unexpected observation joint order')
        if float(self.metadata['policy_dt']) != self.dt:
            raise ValueError('Unexpected policy timestep')
        if (
            self.metadata.get('actor_history_layout') != 'term_major_oldest_to_newest_current_command_then_mode'
            or self.metadata.get('actor_observation_dim') != str(self.observation_size)
            or self.metadata.get('locomotion_mode_index') != str(self.observation_size - 1)
            or self.metadata.get('locomotion_mode_encoding') != '0=standing,1=moving'
        ):
            raise ValueError('Expected a 354-dimensional lower-body policy with locomotion mode at index 353')
        self.mode_threshold = np.float32(self.metadata['locomotion_mode_threshold'])
        if not np.isfinite(self.mode_threshold) or self.mode_threshold < 0:
            raise ValueError('Expected a finite, non-negative locomotion mode threshold')
        self.scale = np.fromstring(self.metadata['action_scale'], sep=',', dtype=np.float32)
        self.kp = np.fromstring(self.metadata['joint_stiffness'], sep=',', dtype=np.float32)[:12]
        self.kd = np.fromstring(self.metadata['joint_damping'], sep=',', dtype=np.float32)[:12]
        for values in (self.scale, self.kp, self.kd):
            if values.shape != (len(self.action_joint_names),) or not np.isfinite(values).all():
                raise ValueError('Expected one finite scale and PD gain pair per leg joint')
        if np.any(self.kp < 0) or np.any(self.kd < 0):
            raise ValueError('Expected non-negative leg PD gains')
        self.reset()

    def reset(self):
        """Call on control start/restart; first sample fills all ten history frames."""
        self.history = None

    def observation(self, q, dq, imu_quat_wxyz, imu_gyro, imu_accelerometer, command):
        """q/dq: 27 joints in JOINT_NAMES order; command: body vx, vy, yaw rate."""
        q = np.asarray(q, dtype=np.float32).reshape(27)
        dq = np.asarray(dq, dtype=np.float32).reshape(27)
        command = np.asarray(command, dtype=np.float32).reshape(3)
        terms = [np.asarray(imu_gyro,dtype=np.float32).reshape(3),
                 np.asarray(imu_accelerometer,dtype=np.float32).reshape(3)*float(self.metadata['imu_acceleration_scale']),
                 gravity(imu_quat_wxyz), q[:12] - NOMINAL,
                 dq[:12]*float(self.metadata['joint_velocity_scale']), q[12:13],
                 dq[12:13]*float(self.metadata['joint_velocity_scale'])]
        if not all(np.isfinite(t).all() for t in terms + [command]):
            raise ValueError('Non-finite input')
        if self.history is None:
            self.history = [np.repeat(t[None,:],10,axis=0) for t in terms]
        else:
            for h,t in zip(self.history,terms):
                h[:-1] = h[1:].copy()
                h[-1] = t
        moving = np.linalg.norm(command[:2]) + np.abs(command[2]) > self.mode_threshold
        mode = np.array([moving], dtype=np.float32)
        return np.concatenate([h.reshape(-1) for h in self.history] + [command, mode]).reshape(
            1, self.observation_size
        )

    def step(self, q, dq, imu_quat_wxyz, imu_gyro, imu_accelerometer, command):
        """Return 12 leg target angles (rad). Does not command waist/arms/hardware."""
        obs = self.observation(q,dq,imu_quat_wxyz,imu_gyro,imu_accelerometer,command)
        action = np.asarray(self._run(obs),dtype=np.float32).reshape(12)
        if not np.isfinite(action).all():
            raise ValueError('Non-finite policy action')
        # Matches deployment clip_actions=null; joint target limits still apply.
        return np.clip(NOMINAL + action * self.scale, LEG_LIMITS[:, 0], LEG_LIMITS[:, 1])

# 90% soft joint limits from the existing deployment XML.
LEG_LIMITS = np.array([[-0.387, 0.387], [-2.8580000000000005, 2.218], [-0.2515000000000003, 2.9615], [-0.0045000000000001705, 2.0745], [-0.8262874, 0.4525514000000001], [-0.2356191, 0.2356191], [-0.387, 0.387], [-2.8580000000000005, 2.218], [-2.9615, 0.2515000000000003], [-0.0045000000000001705, 2.0745], [-0.8262874, 0.4525514000000001], [-0.2356191, 0.2356191]], dtype=np.float32)

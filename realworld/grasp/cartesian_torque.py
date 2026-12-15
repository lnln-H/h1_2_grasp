"""Pure Cartesian impedance calculation; does not publish commands."""
import numpy as np
from scipy.spatial.transform import Rotation


def cartesian_pd_torque(position, rotation, target_position, target_rotation,
                        jacobian, twist, linear_stiffness, angular_stiffness,
                        linear_damping, angular_damping, torque_limit):
    """Map task-frame Cartesian error and measured twist to bounded joint torque.

    `jacobian` rows are linear then angular velocity, all in the same task frame.
    `torque_limit` bounds the additional torque, not total motor torque.
    """
    position = np.asarray(position, dtype=float)
    target_position = np.asarray(target_position, dtype=float)
    rotation = np.asarray(rotation, dtype=float)
    target_rotation = np.asarray(target_rotation, dtype=float)
    jacobian = np.asarray(jacobian, dtype=float)
    twist = np.asarray(twist, dtype=float)
    gains = np.asarray([linear_stiffness, angular_stiffness, linear_damping, angular_damping], dtype=float)
    if (position.shape != (3,) or target_position.shape != (3,) or rotation.shape != (3, 3)
            or target_rotation.shape != (3, 3) or jacobian.ndim != 2 or jacobian.shape[0] != 6
            or twist.shape != (6,) or not all(np.isfinite(x).all() for x in
                (position, target_position, rotation, target_rotation, jacobian, twist, gains))
            or np.any(gains < 0)):
        raise ValueError('Invalid Cartesian impedance input')
    for matrix in (rotation, target_rotation):
        if not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-5) or not np.isclose(np.linalg.det(matrix), 1., atol=1e-5):
            raise ValueError('Cartesian rotations must be proper rotation matrices')
    limit = np.broadcast_to(np.asarray(torque_limit, dtype=float), (jacobian.shape[1],))
    if not np.isfinite(limit).all() or np.any(limit < 0):
        raise ValueError('Additional torque limits must be finite and nonnegative')
    angle = Rotation.from_matrix(target_rotation @ rotation.T).as_rotvec()
    wrench = np.r_[linear_stiffness * (target_position - position) - linear_damping * twist[:3],
                   angular_stiffness * angle - angular_damping * twist[3:]]
    torque = jacobian.T @ wrench
    if not np.isfinite(torque).all():
        raise ValueError('Cartesian compensation torque is not finite')
    return np.clip(torque, -limit, limit)


def limit_additional_torque(extra, gravity, kp, kd, target_q, measured_q, measured_dq, motor_limit):
    """Keep the estimated PD plus feedforward inside the configured motor budget.

    If existing PD/gravity already exceeds a bound, allow only a correction
    towards that bound; do not alter the existing PD or gravity components.
    """
    values = [np.asarray(x, dtype=float) for x in
              (extra, gravity, kp, kd, target_q, measured_q, measured_dq, motor_limit)]
    shape = values[0].shape
    if len(shape) != 1 or any(v.shape != shape or not np.isfinite(v).all() for v in values):
        raise ValueError('Invalid torque budget inputs')
    extra, gravity, kp, kd, target_q, measured_q, measured_dq, motor_limit = values
    if np.any(motor_limit <= 0):
        raise ValueError('Motor torque limits must be positive')
    baseline = gravity + kp * (target_q - measured_q) - kd * measured_dq
    lower = np.minimum(0., -motor_limit - baseline)
    upper = np.maximum(0., motor_limit - baseline)
    result = np.clip(extra, lower, upper)
    # The bridge also bounds the raw feedforward torque separately.
    lower_ff = np.minimum(0., -motor_limit - gravity)
    upper_ff = np.maximum(0., motor_limit - gravity)
    return np.clip(result, lower_ff, upper_ff)


def fresh_additional_torque(extra, sample_time, now, max_sample_age_sec,
                            gravity, kp, kd, target_q, measured_q, measured_dq,
                            motor_limit):
    """Return budget-limited extra torque for a fresh task sample, else None.

    `sample_time` is the monotonic time of the measured state used to compute
    the Cartesian error. A missing or stale sample must contribute no torque.
    """
    if extra is None:
        return None
    if sample_time is None:
        raise ValueError('Cartesian compensation requires a sample time')
    timing = np.asarray([sample_time, now, max_sample_age_sec], dtype=float)
    if not np.isfinite(timing).all() or max_sample_age_sec <= 0:
        raise ValueError('Invalid Cartesian compensation timing')
    age = float(now) - float(sample_time)
    if age < 0. or age > float(max_sample_age_sec):
        return None
    return limit_additional_torque(extra, gravity, kp, kd, target_q,
                                   measured_q, measured_dq, motor_limit)

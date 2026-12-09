"""Pure NumPy PD computation shared by whole-body and single-hand adapters."""

import numpy as np


def pd_torque(target, position, velocity, kp, kd, *, feedforward=0.0, lower=None, upper=None):
    """Compute zero-target-velocity PD plus feedforward, then enforce effort bounds.

    Joint mapping, command rate limiting and actuator ownership belong to the
    caller. This function does not access a simulator or publish robot commands.
    """
    result = (np.asarray(kp) * (np.asarray(target) - np.asarray(position))
              - np.asarray(kd) * np.asarray(velocity) + np.asarray(feedforward))
    if not np.isfinite(result).all():
        raise ValueError("Controller generated non-finite actuator torque")
    if lower is not None or upper is not None:
        result = np.clip(result, lower, upper)
    return result

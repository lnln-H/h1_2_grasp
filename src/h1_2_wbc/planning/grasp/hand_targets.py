"""Common absolute-angle hand tuning for planning and execution."""
import numpy as np


def override_hand_targets(motion, targets, overrides):
    result = dict(targets)
    if not overrides:
        return result
    allowed = {motion.names[i] for i in motion.hand}
    for name, value in overrides.items():
        if name not in allowed:
            raise ValueError(f'Hand tuning must name an active right-hand joint: {name}')
        value = float(value)
        index = motion.names.index(name)
        low, high = motion.model.jnt_range[motion.jids[index]]
        if not np.isfinite(value) or not low <= value <= high:
            raise ValueError(f'Hand tuning angle outside joint bounds (rad): {name}={value}')
        result[name] = value
    return result

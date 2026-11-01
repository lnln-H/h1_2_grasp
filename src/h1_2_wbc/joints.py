"""Shared actuator grouping in source XML order."""

import numpy as np

_HAND_DIGITS = ("thumb_", "index_", "middle_", "ring_", "little_")


def is_hand_joint(name):
    return any(digit in name for digit in _HAND_DIGITS)


def actuator_groups(names):
    """Return body and hand actuator indices, preserving the supplied order."""
    hand = np.array([i for i, name in enumerate(names) if is_hand_joint(name)], dtype=int)
    body = np.array([i for i, name in enumerate(names) if not is_hand_joint(name)], dtype=int)
    return body, hand

"""Body-joint order, motor mapping and actuator grouping."""

import numpy as np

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

MOTOR_INDEX = {name: index for index, name in enumerate(JOINT_NAMES)}
RIGHT_ARM_JOINT_NAMES = JOINT_NAMES[20:27]

_HAND_DIGITS = ("thumb_", "index_", "middle_", "ring_", "little_")


def is_hand_joint(name):
    return any(digit in name for digit in _HAND_DIGITS)


def actuator_groups(names):
    """Return body and hand actuator indices, preserving the supplied order."""
    hand = np.array([i for i, name in enumerate(names) if is_hand_joint(name)], dtype=int)
    body = np.array([i for i, name in enumerate(names) if not is_hand_joint(name)], dtype=int)
    return body, hand

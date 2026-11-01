"""FTP robot joint names and palm frame."""

import numpy as np

RIGHT_ARM_JOINTS = (
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
)

LEFT_ARM_JOINTS = (
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
)

# FTP 模型的掌心力传感器刚体作为 TCP，位置比腕部坐标更适合抓取规划。
RIGHT_WRIST_BODY = "right_palm_force_sensor"
RIGHT_HAND_TCP_OFFSET = np.array([0.0, 0.0, 0.0], dtype=np.float64)


POSITION_IK_SEEDS = (
    (-0.2236, -0.3007, 0.4295, -0.0388, -1.2319, 0.2471, 0.1148),
    (-0.1800, -0.1500, 0.2200, -0.0300, -1.3800, 0.0200, 0.1600),
    (-0.3000, -0.4500, 0.6000, -0.0500, -1.0500, 0.3500, 0.0500),
)

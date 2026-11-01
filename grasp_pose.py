"""保存抓姿的读取与刚体变换工具。"""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class SavedGraspPose:
    name: str
    object_size: np.ndarray
    wrist_position_in_object: np.ndarray
    wrist_quaternion_in_object: np.ndarray
    hand_base_position_in_object: np.ndarray
    open_fingers: dict[str, float]
    closed_fingers: dict[str, float]
    recommended_block_xy: tuple[float, float]
    recommended_block_yaw_rad: float
    pregrasp_clearance_m: float


def load_grasp_pose(path: str | Path) -> SavedGraspPose:
    """从 JSON 载入 FTP 右手相对物块抓姿。"""

    with Path(path).open(encoding="utf-8") as stream:
        payload = json.load(stream)
    wrist = payload["wrist_in_object"]
    hand_base = payload["hand_base_in_object"]
    task = payload["table_task"]
    fingers = payload["finger_targets"]
    return SavedGraspPose(
        name=str(payload["name"]),
        object_size=np.asarray(payload["object"]["size_m"], dtype=np.float64),
        wrist_position_in_object=np.asarray(wrist["position_m"], dtype=np.float64),
        wrist_quaternion_in_object=_normalized(wrist["quaternion_wxyz"]),
        hand_base_position_in_object=np.asarray(hand_base["position_m"], dtype=np.float64),
        open_fingers={name: float(value) for name, value in fingers["open"].items()},
        closed_fingers={name: float(value) for name, value in fingers["closed"].items()},
        recommended_block_xy=tuple(float(value) for value in task["block_xy_m"]),
        recommended_block_yaw_rad=np.deg2rad(float(task["block_yaw_deg"])),
        pregrasp_clearance_m=float(task["pregrasp_clearance_m"]),
    )


def _normalized(values) -> np.ndarray:
    quaternion = np.asarray(values, dtype=np.float64)
    norm = float(np.linalg.norm(quaternion))
    if norm < 1.0e-12:
        raise ValueError("抓姿四元数不能为零")
    return quaternion / norm


def yaw_quaternion(yaw: float) -> np.ndarray:
    return np.array((np.cos(yaw * 0.5), 0.0, 0.0, np.sin(yaw * 0.5)))


def quaternion_multiply(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    """MuJoCo 顺序 (w, x, y, z) 的四元数乘法。"""

    lw, lx, ly, lz = left
    rw, rx, ry, rz = right
    return _normalized(
        (
            lw * rw - lx * rx - ly * ry - lz * rz,
            lw * rx + lx * rw + ly * rz - lz * ry,
            lw * ry - lx * rz + ly * rw + lz * rx,
            lw * rz + lx * ry - ly * rx + lz * rw,
        )
    )


def yaw_rotation(yaw: float) -> np.ndarray:
    cosine, sine = np.cos(yaw), np.sin(yaw)
    return np.array(
        ((cosine, -sine, 0.0), (sine, cosine, 0.0), (0.0, 0.0, 1.0)),
        dtype=np.float64,
    )

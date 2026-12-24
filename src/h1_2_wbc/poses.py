"""保存抓姿的读取与刚体变换工具。"""

from __future__ import annotations

import json
import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np


def latest_migrated_pose(source: Path, compatible) -> Path | None:
    """Find the most recently saved compatible migration of an editor pose."""
    candidates = sorted(source.parent.glob(f"{source.stem}_migrated*.json"),
                        key=lambda candidate: candidate.stat().st_mtime, reverse=True)
    pattern = re.compile(re.escape(source.stem) + r"_migrated(?:_\d+)?\.json$")
    for candidate in candidates:
        if not candidate.is_file() or not pattern.fullmatch(candidate.name):
            continue
        try:
            if compatible(candidate):
                return candidate
        except (OSError, ValueError, KeyError, TypeError):
            continue
    return None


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
    editor_pose: bool = False
    pregrasp_position_in_object: np.ndarray | None = None
    pregrasp_quaternion_in_object: np.ndarray | None = None

    def for_left_hand(self):
        """Reflect only the taught pair in object XZ. Palm frames differ along local X."""
        from dataclasses import replace
        from scipy.spatial.transform import Rotation
        if self.pregrasp_position_in_object is None or self.pregrasp_quaternion_in_object is None:
            raise ValueError("Left grasp requires a complete right-hand taught pair")
        reflection = np.diag([1., -1., 1.])
        def rotation(q):
            matrix = Rotation.from_quat(np.roll(q, -1)).as_matrix()
            return np.roll(Rotation.from_matrix(reflection @ matrix @ np.diag([-1., 1., 1.])).as_quat(), 1)
        def fingers(values):
            return {k.replace("right_", "left_", 1): v for k, v in values.items()}
        return replace(self, wrist_position_in_object=reflection @ self.wrist_position_in_object,
                       wrist_quaternion_in_object=rotation(self.wrist_quaternion_in_object),
                       pregrasp_position_in_object=reflection @ self.pregrasp_position_in_object,
                       pregrasp_quaternion_in_object=rotation(self.pregrasp_quaternion_in_object),
                       open_fingers=fingers(self.open_fingers), closed_fingers=fingers(self.closed_fingers))

    def pregrasp_for(self, grasp_position, grasp_rotation):
        """Carry both taught wrist frames with the same object transform."""
        if self.pregrasp_position_in_object is None:
            return None
        from h1_2_wbc.transforms import quat_matrix
        object_rotation = grasp_rotation @ quat_matrix(self.wrist_quaternion_in_object).T
        return (grasp_position + object_rotation @ (
                    self.pregrasp_position_in_object - self.wrist_position_in_object),
                object_rotation @ quat_matrix(self.pregrasp_quaternion_in_object))


def load_grasp_pose(path: str | Path, *, side="right") -> SavedGraspPose:
    """从 JSON 载入 FTP 相对物块抓姿。"""

    with Path(path).open(encoding="utf-8") as stream:
        payload = json.load(stream)
    if payload.get("version") == 3:
        return _load_editor_pose(payload, path, side)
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


def _load_editor_pose(payload, path, side="right"):
    """Read the editor's object-relative pose and motor targets."""
    from h1_2_wbc.models import MODEL_ID

    if payload.get("model") != MODEL_ID or side not in ("right", "left") or payload.get("side") != side:
        raise ValueError("Whole-body grasp requires a matching FTP editor pose")
    if payload.get("units") != "m,rad" or payload.get("quaternion_order") != "wxyz":
        raise ValueError("Editor pose must use meters, radians, and wxyz quaternions")
    if "wrist_in_object" not in payload or "finger_targets" not in payload:
        raise ValueError("Editor pose lacks relative wrist data; reload and save it using the updated editor")
    wrist, hand, fingers = payload["wrist_in_object"], payload["hand_in_block"], payload["finger_targets"]
    position = np.asarray(wrist["position_m"], dtype=float)
    hand_position = np.asarray(hand["position"], dtype=float)
    size = np.asarray(payload["block_size_m"], dtype=float)
    if any(a.shape != (3,) or not np.isfinite(a).all() for a in (position, hand_position, size)):
        raise ValueError("Invalid editor pose position or object size")
    opened = {name: float(value) for name, value in fingers["open"].items()}
    closed = {name: float(value) for name, value in fingers["closed"].items()}
    if not opened or set(opened) != set(closed) or not all(np.isfinite(list(opened.values()) + list(closed.values()))):
        raise ValueError("Editor pose has invalid finger targets")
    return SavedGraspPose(
        name=Path(path).stem,
        object_size=size,
        wrist_position_in_object=position,
        wrist_quaternion_in_object=_normalized(wrist["quaternion_wxyz"]),
        hand_base_position_in_object=hand_position,
        open_fingers=opened,
        closed_fingers=closed,
        recommended_block_xy=(0.0, 0.0),
        recommended_block_yaw_rad=0.0,
        pregrasp_clearance_m=0.0,
        editor_pose=True,
        pregrasp_position_in_object=(np.asarray(payload['pregrasp_in_object']['position_m'], dtype=float)
                                    if 'pregrasp_in_object' in payload else None),
        pregrasp_quaternion_in_object=(_normalized(payload['pregrasp_in_object']['quaternion_wxyz'])
                                      if 'pregrasp_in_object' in payload else None),
    )


def _normalized(values) -> np.ndarray:
    quaternion = np.asarray(values, dtype=np.float64)
    norm = float(np.linalg.norm(quaternion))
    if quaternion.shape != (4,) or not np.isfinite(quaternion).all() or norm < 1.0e-12:
        raise ValueError("抓姿四元数不能为零")
    return quaternion / norm


def yaw_quaternion(yaw: float) -> np.ndarray:
    return np.array((np.cos(yaw * 0.5), 0.0, 0.0, np.sin(yaw * 0.5)))


def cuboid_symmetries(z_angles=(0.0, 180.0), flip_axes=('x', 'y')):
    """Shared object-local half-turns for vision and saved-grasp candidates."""
    result = [('z', angle, yaw_quaternion(np.deg2rad(angle))) for angle in z_angles]
    for axis, quaternion in (('x', [0., 1., 0., 0.]), ('y', [0., 0., 1., 0.])):
        if axis in flip_axes:
            result.append((axis, 180., np.asarray(quaternion)))
    return result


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

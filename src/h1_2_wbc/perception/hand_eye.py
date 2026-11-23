"""Eye-in-hand calibration from camera images and synchronized robot FK."""

from dataclasses import dataclass
from itertools import combinations

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from h1_2_wbc.transforms import pose_matrix as transform

# T_a_b maps coordinates from b to a. This rotation is its own inverse.
T_GL_OPTICAL = np.diag([1.0, -1.0, -1.0, 1.0])


def grid_board(marker_m=0.030, gap_m=0.008):
    if not np.isfinite([marker_m, gap_m]).all() or min(marker_m, gap_m) <= 0:
        raise ValueError("Marker length and gap must be positive metres")
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    return cv2.aruco.GridBoard((4, 3), marker_m, gap_m, dictionary)


@dataclass(frozen=True)
class Checkerboard:
    """DFvision Q12-200-15, with origin at the first inner corner beside a black outer square."""

    columns: int = 11
    rows: int = 8
    square_size_m: float = 0.015

    def __post_init__(self):
        if (self.columns, self.rows) != (11, 8):
            raise ValueError("DFvision Q12-200-15 requires 11 x 8 inner corners (12 x 9 squares)")
        if not np.isfinite(self.square_size_m) or self.square_size_m <= 0:
            raise ValueError("Square size must be positive metres")

    def object_points(self):
        xy = np.mgrid[:self.columns, :self.rows].T.reshape(-1, 2)
        return np.column_stack((xy, np.zeros(len(xy)))) * self.square_size_m

    def definition(self):
        return {
            "type": "checkerboard",
            "model": "DFvision Q12-200-15",
            "inner_corners": [self.columns, self.rows],
            "square_size_m": self.square_size_m,
            "origin": "inner_corner_adjacent_to_black_outer_corner",
        }


def board_image(board):
    square_px, margin = 80, 80
    width, height = (board.columns + 1) * square_px, (board.rows + 1) * square_px
    image = np.full((height + 2 * margin, width + 2 * margin), 255, dtype=np.uint8)
    for row in range(board.rows + 1):
        for column in range(board.columns + 1):
            if (row + column) % 2 == 0:
                x, y = margin + column * square_px, margin + row * square_px
                image[y:y + square_px, x:x + square_px] = 0
    edges = np.float32([
        [margin, margin], [margin + width, margin],
        [margin + width, margin + height], [margin, margin + height],
    ]) - 0.5
    return image, edges


def board_from_dataset(dataset):
    """Older ArUco manifests retain their original interpretation."""
    spec = dataset.get("board")
    if spec is None:
        return grid_board(dataset["marker_length_m"], dataset["marker_gap_m"])
    if spec["type"] != "checkerboard":
        raise ValueError(f"Unsupported board type: {spec['type']}")
    columns, rows = spec["inner_corners"]
    return Checkerboard(columns, rows, spec["square_size_m"])


def detect_board_points(image, board):
    """Return matched 3D/2D points. A checkerboard must have all 88 corners visible."""
    if isinstance(board, Checkerboard):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        found, corners = cv2.findChessboardCornersSB(
            gray, (board.columns, board.rows),
            flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY,
        )
        if not found:
            return None
        uv = corners.reshape(-1, 2).astype(float)
        xyz = board.object_points()
        # A 12 x 9 board has opposite colors at diagonally opposite outer corners.
        # Anchor the first inner corner next to the BLACK outer corner. This removes
        # the 180-degree corner-order ambiguity independently in each image.
        homography, _ = cv2.findHomography(xyz[:, :2] / board.square_size_m, uv)
        if homography is None:
            return None
        offsets = np.array([[x, y] for y in (-0.08, 0, 0.08) for x in (-0.08, 0, 0.08)])
        cells = np.array([[-0.5, -0.5], [0.5, -0.5], [-0.5, 0.5], [0.5, 0.5]])
        pixels = cv2.perspectiveTransform(
            (cells[:, None, :] + offsets).reshape(-1, 1, 2).astype(np.float32), homography,
        ).reshape(4, len(offsets), 2)
        if (np.any(pixels < 0) or np.any(pixels > np.array(gray.shape[::-1]) - 1)):
            return None
        values = cv2.remap(
            gray, pixels[:, :, 0].astype(np.float32), pixels[:, :, 1].astype(np.float32),
            cv2.INTER_LINEAR,
        ).mean(axis=1)
        contrast = float((values[1] + values[2] - values[0] - values[3]) / 2)
        if abs(contrast) < 20:
            return None
        if contrast < 0:
            uv = uv[::-1].copy()
        return xyz, uv

    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    corners, ids, _ = cv2.aruco.ArucoDetector(board.getDictionary(), params).detectMarkers(image)
    if ids is None:
        return None
    object_points = dict(zip(board.getIds().ravel(), board.getObjPoints()))
    detected = [(i, corner.reshape(4, 2)) for i, corner in zip(ids.ravel(), corners) if i in object_points]
    if len(detected) < 3 or len({i for i, _ in detected}) != len(detected):
        return None
    xyz = np.concatenate([object_points[i] for i, _ in detected]).astype(float)
    uv = np.concatenate([corner for _, corner in detected]).astype(float)
    return xyz, uv


def observe_board(image, board, intrinsics, distortion, rng=None, noise_px=0.0):
    """Return T_optical_target and reprojection RMS, or None for a rejected image."""
    points = detect_board_points(image, board)
    if points is None:
        return None
    xyz, uv = points
    if noise_px:
        uv = uv + rng.normal(0, noise_px, uv.shape)
    ok, rvec, tvec = cv2.solvePnP(xyz, uv, intrinsics, distortion)
    if not ok:
        return None
    rotation, _ = cv2.Rodrigues(rvec)
    translation = tvec.ravel()
    if np.any((xyz @ rotation.T + translation)[:, 2] <= 0):
        return None
    projected, _ = cv2.projectPoints(xyz, rvec, tvec, intrinsics, distortion)
    rms = np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - uv) ** 2, axis=1)))
    return transform(rotation, translation), float(rms)


def validate_transform(value):
    matrix = np.asarray(value, dtype=float)
    if matrix.shape == (4, 4) and np.isfinite(matrix).all():
        rotation = matrix[:3, :3]
        if (np.allclose(matrix[3], [0, 0, 0, 1]) and
                np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5) and
                np.isclose(np.linalg.det(rotation), 1, atol=1e-5)):
            return matrix
    raise ValueError("T_base_hand must be a finite rigid 4x4 transform")


def pose_errors(estimate, reference):
    delta = np.linalg.inv(reference) @ estimate
    return {
        "translation_mm": float(1000 * np.linalg.norm(delta[:3, 3])),
        "rotation_deg": float(Rotation.from_matrix(delta[:3, :3]).magnitude() * 180 / np.pi),
    }


def calibrate(observations):
    """Fit T_hand_optical and verify fixed-target closure on withheld observations."""
    if len(observations) < 10:
        raise ValueError("Need at least 10 accepted frames, including two validation frames")
    held_out = observations[::5]
    training = [row for i, row in enumerate(observations) if i % 5]
    hands = np.stack([row[1] for row in training])
    targets = np.stack([row[2] for row in training])
    pairs = np.asarray(list(combinations(range(len(training)), 2)))
    first, second = pairs.T
    # G_i X C_i = G_j X C_j gives inv(G_j) G_i X = X C_j inv(C_i).
    a = np.linalg.inv(hands[second]) @ hands[first]
    b = targets[second] @ np.linalg.inv(targets[first])
    alpha = Rotation.from_matrix(a[:, :3, :3]).as_rotvec()
    beta = Rotation.from_matrix(b[:, :3, :3]).as_rotvec()
    if min(np.linalg.svd(axes, compute_uv=False)[1] / np.sqrt(len(axes))
           for axes in (alpha, beta)) < 0.03:
        raise ValueError("Hand rotations need more variation around at least two independent axes")

    # Park-Martin rotation solve: log(R_A) = R_X log(R_B).
    u, _, vt = np.linalg.svd(alpha.T @ beta)
    rotation = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    lhs = (a[:, :3, :3] - np.eye(3)).reshape(-1, 3)
    rhs = (b[:, :3, 3] @ rotation.T - a[:, :3, 3]).ravel()
    translation, _, rank, _ = np.linalg.lstsq(lhs, rhs, rcond=None)
    if rank < 3:
        raise ValueError("Robot motion does not constrain all three translation axes")
    based_on_images = transform(rotation, translation)
    fixed_targets = hands @ based_on_images @ targets
    target = transform(
        Rotation.from_matrix(fixed_targets[:, :3, :3]).mean().as_matrix(),
        fixed_targets[:, :3, 3].mean(axis=0),
    )
    runtime_matrix = based_on_images @ T_GL_OPTICAL
    quaternion = Rotation.from_matrix(runtime_matrix[:3, :3]).as_quat()
    return {
        "T_hand_optical": based_on_images.tolist(),
        "hand_eye_optical": {
            "translation": translation.tolist(),
            "quaternion_xyzw": Rotation.from_matrix(rotation).as_quat().tolist(),
        },
        "T_base_target_from_training": target.tolist(),
        "hand_eye_mujoco": {
            "translation": runtime_matrix[:3, 3].tolist(),
            "quaternion_wxyz": quaternion[[3, 0, 1, 2]].tolist(),
        },
        "training_frames": [row[0] for row in training],
        "validation": [
            {"image": name, **pose_errors(hand @ based_on_images @ observation, target)}
            for name, hand, observation, _ in held_out
        ],
        "reprojection_rms_px": {row[0]: row[3] for row in observations},
    }

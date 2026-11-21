"""Regression checks for Q12 inner-corner geometry and frame-to-frame corner order."""

from unittest.mock import patch

import cv2
import numpy as np

from experiments.hand_eye import board_image
from h1_2_wbc.perception.hand_eye import (
    Checkerboard, board_from_dataset, detect_board_points, observe_board,
)


def test_q12_uses_88_inner_corners_with_15_mm_spacing():
    board = Checkerboard()
    xyz = board.object_points()
    assert xyz.shape == (88, 3)
    np.testing.assert_allclose(xyz[1] - xyz[0], [.015, 0, 0])
    np.testing.assert_allclose(xyz[11] - xyz[0], [0, .015, 0])
    assert board_from_dataset({"board": board.definition()}) == board


def test_q12_reversing_detector_order_preserves_board_coordinates():
    board = Checkerboard()
    image, _ = board_image(board)
    found, corners = cv2.findChessboardCornersSB(image, (11, 8))
    assert found
    with patch("cv2.findChessboardCornersSB", return_value=(True, corners)):
        _, first = detect_board_points(image, board)
    with patch("cv2.findChessboardCornersSB", return_value=(True, corners[::-1].copy())):
        _, second = detect_board_points(image, board)
    np.testing.assert_allclose(first, second)
    assert first[0, 0] < first[-1, 0]
    assert first[0, 1] < first[-1, 1]


def test_q12_remains_anchored_after_image_rotates_180_degrees():
    board = Checkerboard()
    image, _ = board_image(board)
    _, original = detect_board_points(image, board)
    _, rotated = detect_board_points(cv2.rotate(image, cv2.ROTATE_180), board)
    expected = np.array(image.shape[::-1]) - 1 - original
    np.testing.assert_allclose(rotated, expected, atol=.2)


def test_pnp_recovers_pose_from_front_view():
    board = Checkerboard()
    image, _ = board_image(board)
    # 80 pixels per 15 mm square at z=0.3 m gives focal length=1600 px.
    k = np.array([[1600., 0, 159.5], [0, 1600., 159.5], [0, 0, 1.]])
    pose, rms = observe_board(image, board, k, np.zeros(5))
    np.testing.assert_allclose(pose[:3, :3], np.eye(3), atol=.001)
    np.testing.assert_allclose(pose[:3, 3], [0, 0, .3], atol=.0001)
    assert rms < .1


def test_legacy_aruco_dataset_keeps_its_board_geometry():
    board = board_from_dataset({"marker_length_m": .03, "marker_gap_m": .008})
    assert list(board.getGridSize()) == [4, 3]
    np.testing.assert_allclose(board.getObjPoints()[0][1], [.03, 0, 0])


def test_unreadable_board_is_rejected():
    assert detect_board_points(np.full((480, 640), 127, dtype=np.uint8), Checkerboard()) is None

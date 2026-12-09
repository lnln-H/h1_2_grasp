"""Shared camera overlays and whole-body viewpoint for UI and evidence."""

import cv2
import numpy as np


def upright_preview_angle(model, data):
    """Display-only roll correction: project world up into the wrist image."""
    camera_id = model.camera("wrist_camera").id
    rotation = data.cam_xmat[camera_id].reshape(3, 3)
    right, up = rotation[2, 0], rotation[2, 1]
    if np.hypot(right, up) < 1e-4:
        return None  # Looking vertically: world up has no image-plane direction.
    return float(np.degrees(np.arctan2(right, up)))


def matching_hand_angle(model, data, overview_camera):
    """Match the projected index-finger direction in the two displayed views."""
    points = np.array([data.body("right_index_1").xpos, data.site("index_tip").xpos])
    cid = model.camera("wrist_camera").id
    local = (points - data.cam_xpos[cid]) @ data.cam_xmat[cid].reshape(3, 3)
    depth = -local[:, 2]
    main = points - np.asarray(overview_camera.pos)
    main_depth = main @ np.asarray(overview_camera.get_front())
    if np.any(depth <= 1e-4) or np.any(main_depth <= 1e-4):
        return upright_preview_angle(model, data)
    wrist = np.column_stack([local[:, 0] / depth, -local[:, 1] / depth])
    overview = np.column_stack([main @ np.asarray(overview_camera.get_right()) / main_depth,
                               -main @ np.asarray(overview_camera.get_up()) / main_depth])
    a, b = wrist[1] - wrist[0], overview[1] - overview[0]
    if min(np.linalg.norm(a), np.linalg.norm(b)) < 1e-4:
        return upright_preview_angle(model, data)
    angle = np.degrees(np.arctan2(a[1], a[0]) - np.arctan2(b[1], b[0]))
    return float((angle + 180) % 360 - 180)


def rotate_preview(image, angle):
    """Rotate the display with a full-size canvas; never alter sensor pixels."""
    height, width = image.shape[:2]
    matrix = cv2.getRotationMatrix2D((width / 2, height / 2), angle, 1)
    c, s = abs(matrix[0, 0]), abs(matrix[0, 1])
    out_width = int(np.ceil(width * c + height * s))
    out_height = int(np.ceil(height * c + width * s))
    matrix[:, 2] += [(out_width - width) / 2, (out_height - height) / 2]
    return cv2.warpAffine(image, matrix, (out_width, out_height), borderValue=(25, 30, 35))


def camera_overlay(w, stage="MANUAL: B=ON N=OFF G=grasp", paused=False, preview_angle=0.0):
    image = cv2.cvtColor(w.last_rgb, cv2.COLOR_RGB2BGR)
    if w.observation and "bbox" in w.observation:
        x1, y1, x2, y2 = w.observation["bbox"]
        cv2.rectangle(image, (x1, y1), (x2, y2), (80, 230, 80), 2)
    elif w.observation and w.observation.get("source") == "foundationpose":
        score = float(w.observation.get("score", 0.0))
        cv2.putText(image, f"FoundationPose | score {score:.3f}", (10, 58),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (80, 230, 80), 1)
    obs = w.switch_observation
    if obs is not None:
        x1, y1, x2, y2 = obs["bbox"]
        cv2.rectangle(image, (x1, y1), (x2, y2), (255, 200, 20), 2)
    if abs(preview_angle) > 0.01:
        image = rotate_preview(image, preview_angle)
    height, width = image.shape[:2]
    if obs is not None:
        state = "ON" if obs["state"] is True else "OFF" if obs["state"] is False else "UNKNOWN"
        cx, cy, cz = obs["center"]
        text = f"SWITCH {state} | RGB-D [{cx:.3f}, {cy:.3f}, {cz:.3f}] m"
        cv2.rectangle(image, (0, height - 33), (width, height), (25, 30, 35), -1)
        cv2.putText(image, text, (8, height - 11), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (255, 220, 100), 1)
    cv2.rectangle(image, (0, 0), (width, 35), (25, 30, 35), -1)
    label = ("PAUSED | " if paused else "") + f"{stage} | t={w.last_camera:.2f}s"
    cv2.putText(image, label, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (240, 240, 240), 1)
    return image

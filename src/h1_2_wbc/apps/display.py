"""Shared camera overlays and whole-body viewpoint for UI and evidence."""

import cv2


def configure_overview(camera):
    camera.lookat[:] = [0.25, -0.08, 1.0]
    camera.distance, camera.azimuth, camera.elevation = 3.1, 80, -12


def camera_overlay(w, stage="MANUAL: B=ON N=OFF G=grasp", paused=False):
    image = cv2.cvtColor(w.last_rgb, cv2.COLOR_RGB2BGR)
    if w.observation:
        x1, y1, x2, y2 = w.observation["bbox"]
        cv2.rectangle(image, (x1, y1), (x2, y2), (80, 230, 80), 2)
    obs = w.switch_observation
    if obs is not None:
        x1, y1, x2, y2 = obs["bbox"]
        cv2.rectangle(image, (x1, y1), (x2, y2), (255, 200, 20), 2)
        state = "ON" if obs["state"] is True else "OFF" if obs["state"] is False else "UNKNOWN"
        cx, cy, cz = obs["center"]
        text = f"SWITCH {state} | RGB-D [{cx:.3f}, {cy:.3f}, {cz:.3f}] m"
        cv2.rectangle(image, (0, 447), (640, 480), (25, 30, 35), -1)
        cv2.putText(image, text, (8, 469), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (255, 220, 100), 1)
    cv2.rectangle(image, (0, 0), (640, 35), (25, 30, 35), -1)
    label = ("PAUSED | " if paused else "") + stage
    cv2.putText(image, label, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (240, 240, 240), 1)
    return image

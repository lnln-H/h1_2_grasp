"""腕部 RGB-D 感知：颜色分割、深度几何和开关状态识别。"""

import cv2
import numpy as np
from scipy.optimize import least_squares


class WristVision:
    def __init__(self, environment):
        self.model = environment.model
        self.data = environment.data
        self.config = environment.config

    def pixels_to_world(self, xx, yy, depth):
        """Depth + calibrated camera pose from robot FK; no target body pose."""
        cam = self.model.camera("wrist_camera").id
        height, width = depth.shape
        focal = 0.5 * height / np.tan(np.deg2rad(self.model.cam_fovy[cam]) / 2)
        z = depth[yy, xx]
        points = np.column_stack([(xx - (width - 1) / 2) * z / focal, -(yy - (height - 1) / 2) * z / focal, -z])
        return points @ self.data.cam_xmat[cam].reshape(3, 3).T + self.data.cam_xpos[cam]

    def estimate_switch(self, rgb, depth):
        """Blue rectangular wall-switch frame -> RGB-D plane and frame pose.

        Uses no simulator body/site pose, object segmentation IDs or hinge angle.
        Colour is an explicit baseline appearance prior, not general recognition.
        """
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        mask = (
            (hsv[:, :, 0] > 98)
            & (hsv[:, :, 0] < 125)
            & (hsv[:, :, 1] > 110)
            & (hsv[:, :, 2] > 45)
            & (depth > 0.035)
            & (depth < 1.5)
        ).astype(np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        if count < 2:
            return None
        best = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
        if stats[best, cv2.CC_STAT_AREA] < 80:
            return None
        yy, xx = np.where(labels == best)
        points = self.pixels_to_world(xx, yy, depth)
        # The frame front plane dominates its thin side faces.
        mid = np.median(points, axis=0)
        _, _, vt = np.linalg.svd(points - mid, full_matrices=False)
        normal = vt[-1]
        distances = (points - mid) @ normal
        plane = points[np.abs(distances - np.median(distances)) < 0.003]
        if len(plane) < 60:
            return None
        mid = np.mean(plane, axis=0)
        _, _, vt = np.linalg.svd(plane - mid, full_matrices=False)
        normal = vt[-1]
        cam = self.model.camera("wrist_camera").id
        if np.dot(normal, self.data.cam_xpos[cam] - mid) < 0:
            normal = -normal
        up = np.array([0.0, 0.0, 1.0]) - normal[2] * normal
        if np.linalg.norm(up) < 0.7:
            return None
        up /= np.linalg.norm(up)
        right = np.cross(up, normal)
        u, v = plane @ right, plane @ up
        ulo, uhi = np.percentile(u, [1, 99])
        vlo, vhi = np.percentile(v, [1, 99])
        width, height = uhi - ulo, vhi - vlo
        # Reject small blue highlights, large walls and incomplete edge crops.
        if not (0.075 < width < 0.15 and 0.075 < height < 0.15):
            return None
        if xx.min() < 3 or xx.max() > rgb.shape[1] - 4 or yy.min() < 3 or yy.max() > rgb.shape[0] - 4:
            return None
        # Fit the known square frame perimeter, rather than taking the visible
        # bounding-box center: a finger can occlude one edge at close range.
        initial = np.array([(ulo + uhi) / 2, (vlo + vhi) / 2])
        fit = least_squares(
            lambda c: np.maximum(np.abs(u - c[0]), np.abs(v - c[1])) - 0.0505,
            initial,
            bounds=(initial - 0.04, initial + 0.04),
            loss="soft_l1",
            f_scale=0.002,
            max_nfev=60,
        )
        frame_rms = float(np.sqrt(np.mean(fit.fun**2)))
        if frame_rms > 0.005:
            return None
        center = fit.x[0] * right + fit.x[1] * up + np.median(plane @ normal) * normal
        # Estimate rocker state from its white face depth gradient. Static face
        # border is excluded by an inner ROI; black I/O marks are excluded by HSV.
        neutral = (hsv[:, :, 1] < 70) & (hsv[:, :, 2] > 100) & (depth > 0.035) & (depth < 1.5)
        roi = np.zeros(depth.shape, dtype=bool)
        roi[yy.min() : yy.max() + 1, xx.min() : xx.max() + 1] = True
        neutral &= roi
        ys, xs = np.where(neutral)
        cloud = self.pixels_to_world(xs, ys, depth)
        delta = cloud - center
        du, dv, dn = delta @ right, delta @ up, delta @ normal
        valid = (np.abs(du) < 0.018) & (np.abs(dn) < 0.05)
        top = dn[valid & (dv > 0.013) & (dv < 0.028)]
        bottom = dn[valid & (dv < -0.013) & (dv > -0.028)]
        state, slope = None, None
        if len(top) > 12 and len(bottom) > 12:
            slope = float(np.median(top) - np.median(bottom))
            if slope < -0.005:
                state = True
            elif slope > 0.005:
                state = False
        return dict(
            center=center,
            normal=normal,
            up=up,
            width=width,
            height=height,
            state=state,
            rocker_depth_difference=slope,
            frame_fit_rms=frame_rms,
            plane_rms=float(np.std((plane - center) @ normal)),
            pixels=len(plane),
            bbox=[int(xx.min()), int(yy.min()), int(xx.max()), int(yy.max())],
            time=float(self.data.time),
        )

    def estimate_object(self, rgb, depth):
        # Only rendered RGB, depth and camera extrinsics are used here.
        # No object xpos / segmentation IDs enter perception or grasp planning.
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        mask = (
            ((hsv[:, :, 0] < 12) | (hsv[:, :, 0] > 170))
            & (hsv[:, :, 1] > 125)
            & (hsv[:, :, 2] > 70)
            & (depth > 0.025)
            & (depth < 1.2)
        ).astype(np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        if count < 2:
            return None
        best = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
        if stats[best, cv2.CC_STAT_AREA] < 35:
            return None
        yy, xx = np.where(labels == best)
        z = depth[yy, xx]
        # MuJoCo/OpenGL camera: x right, y up, -z forward.
        cam = self.model.camera("wrist_camera").id
        focal = 0.5 * rgb.shape[0] / np.tan(np.deg2rad(self.model.cam_fovy[cam]) / 2)
        pcam = np.column_stack(
            [(xx - (rgb.shape[1] - 1) / 2) * z / focal, -(yy - (rgb.shape[0] - 1) / 2) * z / focal, -z]
        )
        rotation = self.data.cam_xmat[cam].reshape(3, 3)
        points = pcam @ rotation.T + self.data.cam_xpos[cam]
        # Known box dimensions and tabletop: estimate XY from visible surface
        # bounds, fix center height at table + half box height.
        lo, hi = np.percentile(points, [3, 97], axis=0)
        center = (lo + hi) / 2
        center[2] = self.config["table_height"] + 0.02
        return {
            "position": center,
            "pixels": len(xx),
            "bbox": [int(xx.min()), int(yy.min()), int(xx.max()), int(yy.max())],
        }

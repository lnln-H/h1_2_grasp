"""腕部 RGB-D 感知：颜色分割、深度几何和开关状态识别。"""

import cv2
import numpy as np
from scipy.optimize import least_squares


class WristVision:
    def __init__(self, environment):
        self.model = environment.model
        self.data = environment.data
        self.config = environment.config
        self.settings = environment.settings.perception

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
        cfg = self.settings.switch
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        mask = (
            (hsv[:, :, 0] > cfg.hsv_lower[0])
            & (hsv[:, :, 0] < cfg.hsv_upper[0])
            & (hsv[:, :, 1] > cfg.hsv_lower[1])
            & (hsv[:, :, 2] > cfg.hsv_lower[2])
            & (depth > cfg.depth_range[0])
            & (depth < cfg.depth_range[1])
        ).astype(np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        if count < 2:
            return None
        best = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
        if stats[best, cv2.CC_STAT_AREA] < cfg.min_pixels:
            return None
        yy, xx = np.where(labels == best)
        points = self.pixels_to_world(xx, yy, depth)
        # The frame front plane dominates its thin side faces.
        mid = np.median(points, axis=0)
        _, _, vt = np.linalg.svd(points - mid, full_matrices=False)
        normal = vt[-1]
        distances = (points - mid) @ normal
        plane = points[np.abs(distances - np.median(distances)) < cfg.plane_inlier_distance]
        if len(plane) < cfg.min_plane_points:
            return None
        mid = np.mean(plane, axis=0)
        _, _, vt = np.linalg.svd(plane - mid, full_matrices=False)
        normal = vt[-1]
        cam = self.model.camera("wrist_camera").id
        if np.dot(normal, self.data.cam_xpos[cam] - mid) < 0:
            normal = -normal
        up = np.array([0.0, 0.0, 1.0]) - normal[2] * normal
        if np.linalg.norm(up) < cfg.min_up_projection:
            return None
        up /= np.linalg.norm(up)
        right = np.cross(up, normal)
        u, v = plane @ right, plane @ up
        ulo, uhi = np.percentile(u, cfg.percentiles)
        vlo, vhi = np.percentile(v, cfg.percentiles)
        width, height = uhi - ulo, vhi - vlo
        # Reject small blue highlights, large walls and incomplete edge crops.
        if not (
            cfg.frame_size_range[0] < width < cfg.frame_size_range[1]
            and cfg.frame_size_range[0] < height < cfg.frame_size_range[1]
        ):
            return None
        if (
            xx.min() < cfg.image_border
            or xx.max() > rgb.shape[1] - cfg.image_border - 1
            or yy.min() < cfg.image_border
            or yy.max() > rgb.shape[0] - cfg.image_border - 1
        ):
            return None
        # Fit the known square frame perimeter, rather than taking the visible
        # bounding-box center: a finger can occlude one edge at close range.
        initial = np.array([(ulo + uhi) / 2, (vlo + vhi) / 2])
        fit = least_squares(
            lambda c: np.maximum(np.abs(u - c[0]), np.abs(v - c[1])) - cfg.frame_half_size,
            initial,
            bounds=(initial - cfg.fit_bound, initial + cfg.fit_bound),
            loss="soft_l1",
            f_scale=cfg.fit_loss_scale,
            max_nfev=cfg.fit_max_nfev,
        )
        frame_rms = float(np.sqrt(np.mean(fit.fun**2)))
        if frame_rms > cfg.max_frame_rms:
            return None
        center = fit.x[0] * right + fit.x[1] * up + np.median(plane @ normal) * normal
        # Estimate rocker state from its white face depth gradient. Static face
        # border is excluded by an inner ROI; black I/O marks are excluded by HSV.
        neutral = (
            (hsv[:, :, 1] < cfg.neutral_max_saturation)
            & (hsv[:, :, 2] > cfg.neutral_min_value)
            & (depth > cfg.depth_range[0])
            & (depth < cfg.depth_range[1])
        )
        roi = np.zeros(depth.shape, dtype=bool)
        roi[yy.min() : yy.max() + 1, xx.min() : xx.max() + 1] = True
        neutral &= roi
        ys, xs = np.where(neutral)
        cloud = self.pixels_to_world(xs, ys, depth)
        delta = cloud - center
        du, dv, dn = delta @ right, delta @ up, delta @ normal
        valid = (np.abs(du) < cfg.rocker_half_width) & (np.abs(dn) < cfg.rocker_max_depth)
        top = dn[valid & (dv > cfg.rocker_up_range[0]) & (dv < cfg.rocker_up_range[1])]
        bottom = dn[valid & (dv < -cfg.rocker_up_range[0]) & (dv > -cfg.rocker_up_range[1])]
        state, slope = None, None
        if len(top) > cfg.min_rocker_points and len(bottom) > cfg.min_rocker_points:
            slope = float(np.median(top) - np.median(bottom))
            if slope < -cfg.state_depth_threshold:
                state = True
            elif slope > cfg.state_depth_threshold:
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
        cfg = self.settings.object
        # Only rendered RGB, depth and camera extrinsics are used here.
        # No object xpos / segmentation IDs enter perception or grasp planning.
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        mask = (
            ((hsv[:, :, 0] < cfg.hue_low) | (hsv[:, :, 0] > cfg.hue_high))
            & (hsv[:, :, 1] > cfg.min_saturation)
            & (hsv[:, :, 2] > cfg.min_value)
            & (depth > cfg.depth_range[0])
            & (depth < cfg.depth_range[1])
        ).astype(np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        if count < 2:
            return None
        best = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
        if stats[best, cv2.CC_STAT_AREA] < cfg.min_pixels:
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
        lo, hi = np.percentile(points, cfg.percentiles, axis=0)
        center = (lo + hi) / 2
        center[2] = self.config["table_height"] + self.model.geom("object_geom").size[2]
        return {
            "position": center,
            "pixels": len(xx),
            "bbox": [int(xx.min()), int(yy.min()), int(xx.max()), int(yy.max())],
        }

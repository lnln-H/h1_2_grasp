"""腕部 RGB-D 感知：颜色分割、深度几何和开关状态识别。"""

import cv2
import mujoco
import numpy as np
from scipy.optimize import least_squares

from h1_2_wbc.transforms import quat_matrix


class WristVision:
    def __init__(self, environment):
        self.model = environment.model
        self.data = environment.data
        self.config = environment.config
        self.settings = environment.settings.perception
        intrinsics = self.settings.camera
        if (intrinsics.width, intrinsics.height) != (
            environment.settings.scene.camera.width,
            environment.settings.scene.camera.height,
        ):
            raise ValueError("Calibrated camera resolution does not match the rendered RGB-D stream")
        values = np.array([intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy], dtype=float)
        if not np.isfinite(values).all() or np.any(values[:2] <= 0):
            raise ValueError("Camera intrinsics must be finite with positive focal lengths")
        self.fx, self.fy, self.cx, self.cy = values
        try:
            self.reference_body = self.model.body(self.settings.hand_eye.reference_body).id
        except KeyError as error:
            raise ValueError(f"Unknown hand-eye reference body: {self.settings.hand_eye.reference_body}") from error
        self.reference_to_camera_translation = np.asarray(self.settings.hand_eye.translation, dtype=float)
        self.reference_to_camera_rotation = quat_matrix(
            np.asarray(self.settings.hand_eye.quaternion_wxyz, dtype=float)
        )
        if self.reference_to_camera_translation.shape != (3,) or not np.isfinite(
            self.reference_to_camera_translation
        ).all():
            raise ValueError("Hand-eye translation must contain three finite values")
        self._object_pose_rejection_shown = False

    def camera_pose(self):
        """World camera pose from measured robot FK and the hand-eye result."""
        reference_rotation = self.data.xmat[self.reference_body].reshape(3, 3)
        rotation = reference_rotation @ self.reference_to_camera_rotation
        position = self.data.xpos[self.reference_body] + reference_rotation @ self.reference_to_camera_translation
        return position, rotation

    def pixels_to_camera(self, xx, yy, depth):
        """Back-project registered depth pixels into the optical frame."""
        z = depth[yy, xx]
        return np.column_stack([(xx - self.cx) * z / self.fx, -(yy - self.cy) * z / self.fy, -z])

    def pixels_to_world(self, xx, yy, depth):
        """Depth + calibrated camera pose from robot FK; no target body pose."""
        position, rotation = self.camera_pose()
        return self.pixels_to_camera(xx, yy, depth) @ rotation.T + position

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
        camera_position, _ = self.camera_pose()
        if np.dot(normal, camera_position - mid) < 0:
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

    def _object_pixels(self, rgb, depth):
        """Return configured object-colour pixels, without 3-D pose estimation."""
        cfg = self.settings.object
        # Only rendered RGB, depth and camera extrinsics are used here.
        # No object xpos / segmentation IDs enter perception or grasp planning.
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        ranges = cfg.get("hue_ranges")
        if ranges is None:
            hue_mask = (hsv[:, :, 0] < cfg.hue_low) | (hsv[:, :, 0] > cfg.hue_high)
        else:
            ranges = np.asarray(ranges, dtype=float)
            if (ranges.ndim != 2 or ranges.shape[1] != 2 or not len(ranges)
                    or not np.isfinite(ranges).all() or np.any(ranges < 0)
                    or np.any(ranges > 179) or np.any(ranges[:, 0] > ranges[:, 1])):
                raise ValueError("Object hue_ranges must contain [low, high] pairs within 0..179")
            hue_mask = np.zeros(hsv.shape[:2], dtype=bool)
            for low, high in ranges:
                hue_mask |= (hsv[:, :, 0] >= low) & (hsv[:, :, 0] <= high)
        mask = (
            hue_mask
            & (hsv[:, :, 1] > cfg.min_saturation)
            & (hsv[:, :, 2] > cfg.min_value)
            & (depth > cfg.depth_range[0])
            & (depth < cfg.depth_range[1])
        ).astype(np.uint8)
        erosion = int(cfg.get("mask_erode_iterations", 0))
        if erosion < 0:
            raise ValueError("Object mask_erode_iterations must be non-negative")
        if erosion:
            # RGB antialiasing can mark a boundary pixel red while the depth
            # buffer still belongs to the background. Those few pixels are
            # catastrophic for an oriented 3-D bounding rectangle.
            mask = cv2.erode(mask, np.ones((3, 3), np.uint8), iterations=erosion)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        if count < 2:
            return None
        component_ids = 1 + np.flatnonzero(stats[1:, cv2.CC_STAT_AREA] >= int(cfg.min_component_pixels))
        if not len(component_ids):
            return None
        yy, xx = np.where(np.isin(labels, component_ids))
        if len(xx) < cfg.min_pixels:
            return None
        return yy, xx

    def object_prompt_box(self, rgb, depth):
        """Return only a 2-D SAM2 prompt; do not infer a world pose here."""
        pixels = self._object_pixels(rgb, depth)
        if pixels is None:
            return None
        yy, xx = pixels
        return [int(xx.min()), int(yy.min()), int(xx.max()), int(yy.max())]

    def estimate_object(self, rgb, depth):
        cfg = self.settings.object
        pixels = self._object_pixels(rgb, depth)
        if pixels is None:
            return None
        yy, xx = pixels
        points = self.pixels_to_world(xx, yy, depth)
        trim = float(cfg.get("point_trim_percentile", 0.0))
        if not 0 <= trim < 50:
            raise ValueError("Object point_trim_percentile must be in [0, 50)")
        if trim:
            lo_trim, hi_trim = np.percentile(points, [trim, 100 - trim], axis=0)
            keep = np.all((points >= lo_trim) & (points <= hi_trim), axis=1)
            points = points[keep]
            if len(points) < cfg.min_pixels:
                return None
        yaw = None
        if cfg.get("estimate_yaw", False):
            center, yaw, pose_quality = self._object_pose_from_visible_surfaces(cfg, points)
            if center is None:
                return None
        elif cfg.get("visible_faces_xy") is not None:
            center = self._object_center_from_visible_faces(cfg, points)
        else:
            # Legacy baseline: visible surface bounds plus the tabletop prior.
            lo, hi = np.percentile(points, cfg.percentiles, axis=0)
            center = (lo + hi) / 2
            center[2] = self.config["table_height"] + self.model.geom("object_geom").size[2]
        observation = {
            "position": center,
            "pixels": len(xx),
            "bbox": [int(xx.min()), int(yy.min()), int(xx.max()), int(yy.max())],
        }
        if yaw is not None:
            observation.update(
                yaw_rad=float(yaw),
                quaternion=np.array([np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]),
                pose_quality=pose_quality,
            )
        return observation

    def _object_pose_from_visible_surfaces(self, cfg, points):
        """Estimate an upright cuboid's XYZ and yaw from partial RGB-D surfaces.

        The hand hides most of the top face at the unchanged initial posture,
        but the visible side surfaces retain the cuboid's long-axis direction.
        Their oriented XY rectangle provides yaw. Camera-side face selection
        plus the known half-extents reconstructs the occluded centre, without
        reading a simulator body pose or segmentation ID.
        """
        half = np.asarray(cfg.half_extents, dtype=float)
        if half.shape != (3,) or np.any(half <= 0):
            raise ValueError("Object half_extents must contain three positive values")
        rectangle = cv2.minAreaRect(np.asarray(points[:, :2], dtype=np.float32))
        box = cv2.boxPoints(rectangle).astype(float)
        edges = np.roll(box, -1, axis=0) - box
        lengths = np.linalg.norm(edges, axis=1)
        long_edge = edges[int(np.argmax(lengths))]
        long_length = float(np.max(lengths))
        short_length = float(np.min(lengths))
        if long_length <= 1e-9 or short_length <= 1e-9:
            self._show_object_pose_rejection("visible-surface rectangle is degenerate")
            return None, None, None
        minimum_long = float(cfg.minimum_visible_long_edge)
        minimum_ratio = float(cfg.minimum_visible_axis_ratio)
        if long_length < minimum_long or long_length / short_length < minimum_ratio:
            self._show_object_pose_rejection(
                f"visible rectangle {short_length:.4f} x {long_length:.4f} m "
                "does not expose a reliable long axis"
            )
            return None, None, None

        object_y = long_edge / long_length
        object_x = np.array([object_y[1], -object_y[0]])
        yaw = float(np.arctan2(object_x[1], object_x[0]))
        object_rotation = np.column_stack((object_x, object_y))
        if cfg.get("full_footprint", False):
            expected = np.sort(2 * half[:2])
            measured = np.array([short_length, long_length])
            tolerance = np.asarray(cfg.footprint_size_tolerance, dtype=float)
            if tolerance.shape != (2,) or np.any(tolerance <= 0):
                raise ValueError("Object footprint_size_tolerance must contain two positive values")
            if np.any(np.abs(measured - expected) > tolerance):
                self._show_object_pose_rejection(
                    f"visual footprint {np.array2string(measured, precision=4)} m "
                    f"does not match {np.array2string(expected, precision=4)} m"
                )
                return None, None, None
            center = np.array(
                [rectangle[0][0], rectangle[0][1],
                 np.percentile(points[:, 2], float(cfg.center_z_percentile)) - half[2]],
                dtype=float,
            )
            return center, yaw, {
                "visible_pixels": int(len(points)),
                "visible_rectangle_size": measured,
                "full_footprint": True,
            }
        local = points[:, :2] @ object_rotation
        low, high = (float(value) for value in cfg.surface_percentiles)
        lo, hi = np.percentile(local, [low, high], axis=0)
        support_band = float(cfg.face_support_band)
        if not np.isfinite(support_band) or support_band <= 0:
            raise ValueError("Object face_support_band must be positive")
        low_support = np.sum(local <= lo + support_band, axis=0)
        high_support = np.sum(local >= hi - support_band, axis=0)
        camera_position, _ = self.camera_pose()
        camera_local = camera_position[:2] @ object_rotation
        # The short-axis side plane is directly visible, so camera side is the
        # reliable choice there. Occluding fingers can hide the camera-facing
        # end of the long axis, so choose its better-supported measured end.
        visible_faces = np.where(high_support > low_support, "max", "min")
        visible_faces[0] = "max" if camera_local[0] >= (lo[0] + hi[0]) / 2 else "min"
        center_local = np.array(
            [hi[axis] - half[axis] if face == "max" else lo[axis] + half[axis]
             for axis, face in enumerate(visible_faces)]
        )
        center = np.empty(3)
        center[:2] = center_local @ object_rotation.T
        center[2] = np.percentile(points[:, 2], float(cfg.center_z_percentile)) - half[2]
        quality = {
            "visible_pixels": int(len(points)),
            "visible_rectangle_size": np.array([short_length, long_length]),
            "visible_faces_xy": visible_faces.tolist(),
            "face_support_low": low_support,
            "face_support_high": high_support,
        }
        return center, yaw, quality

    def _show_object_pose_rejection(self, reason):
        """Print one actionable reason instead of silently timing out."""
        if not self._object_pose_rejection_shown:
            print(f"RGB-D object pose rejected: {reason}", flush=True)
            self._object_pose_rejection_shown = True

    def _object_center_from_visible_faces(self, cfg, points):
        """Reconstruct the cuboid centre from the two calibrated visible faces."""
        low, high = cfg.surface_percentiles
        yaw = float(cfg.yaw_rad)
        object_rotation = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
        object_points = points[:, :2] @ object_rotation
        lo, hi = np.percentile(object_points, [low, high], axis=0)
        half = np.asarray(cfg.half_extents, dtype=float)
        if half.shape != (3,) or np.any(half <= 0):
            raise ValueError("Object half_extents must contain three positive values")
        visible_faces = tuple(cfg.visible_faces_xy)
        if len(visible_faces) != 2 or any(face not in ("min", "max") for face in visible_faces):
            raise ValueError("Object visible_faces_xy must contain two values chosen from min/max")
        # At the calibrated posture the camera always sees the same two side
        # faces. Reconstruct the centre from those surfaces directly; choosing
        # the candidate nearest the workspace centre biases the grasp whenever
        # the box is away from that centre.
        center_local = np.array(
            [
                lo[axis] + half[axis] if face == "min" else hi[axis] - half[axis]
                for axis, face in enumerate(visible_faces)
            ]
        )
        center = np.empty(3)
        center[:2] = center_local @ object_rotation.T
        center[2] = np.percentile(points[:, 2], high) - half[2]
        return center

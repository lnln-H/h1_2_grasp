"""Saved hand templates, object symmetries, and candidate wrist targets."""

import mujoco
import numpy as np
from pathlib import Path
from h1_2_wbc.configuration import asset_path
from h1_2_wbc.paths import PROJECT_DIR
from h1_2_wbc.poses import latest_migrated_pose, load_grasp_pose, quaternion_multiply, cuboid_symmetries
from h1_2_wbc.transforms import quat_matrix
from h1_2_wbc.perception.pose_geometry import upright_cuboid_pose


class GraspTemplateMixin:
    def _grasp_object_quaternion(self, quaternion):
        """Shared object-axis convention for both platforms and candidate tools."""
        if self.config.perception.pose_tracker.get("upright_symmetric_cuboid", False):
            return upright_cuboid_pose(quaternion)
        return np.asarray(quaternion, dtype=float).copy()

    def _resolve_pose_path(self, value):
        requested = Path(value).expanduser()
        project = PROJECT_DIR / requested
        if requested.is_absolute():
            return requested.resolve()
        return project.resolve() if project.is_file() else asset_path(requested)

    def _pose_specs(self):
        """Resolve candidates and their optional rotation applicability limit."""
        if self.cfg.grasp_pose is not None:
            return [(
                self._resolve_pose_path(self.cfg.grasp_pose),
                None,
                np.zeros(3),
                0.0,
                float(self.cfg.approach_thumb_yaw),
            )]
        configured = self.cfg.get("grasp_poses", [])
        if configured:
            specs = []
            for value in configured:
                if isinstance(value, str):
                    specs.append((
                        self._resolve_pose_path(value),
                        None,
                        np.zeros(3),
                        0.0,
                        float(self.cfg.approach_thumb_yaw),
                    ))
                else:
                    if not bool(value.get("enabled", True)):
                        continue
                    limit = value.get("max_initial_rotation_error_deg")
                    if self.motion.ik_method == "solve_then_interpolate":
                        limit = value.get(
                            "max_initial_rotation_error_deg_one_shot",
                            limit,
                        )
                    offset = np.asarray(value.get("world_position_offset_m", [0.0, 0.0, 0.0]), dtype=float)
                    bias = float(value.get("selection_bias", 0.0))
                    approach_thumb_yaw = float(
                        value.get("approach_thumb_yaw", self.cfg.approach_thumb_yaw)
                    )
                    if offset.shape != (3,) or not np.isfinite(offset).all():
                        raise ValueError("grasp-pose world_position_offset_m must be a finite 3-vector")
                    if not np.isfinite(bias) or bias < 0:
                        raise ValueError("grasp-pose selection_bias must be finite and non-negative")
                    if not np.isfinite(approach_thumb_yaw):
                        raise ValueError("grasp-pose approach_thumb_yaw must be finite")
                    specs.append(
                        (
                            self._resolve_pose_path(value.path),
                            None if limit is None else float(limit),
                            offset,
                            bias,
                            approach_thumb_yaw,
                        )
                    )
            if not specs:
                raise ValueError("task.grasp_poses must enable at least one grasp pose")
            return specs
        source = PROJECT_DIR / "grasp_poses/ftp_right.json"
        size = 2 * self.motion.model.geom("object_geom").size

        def compatible(path):
            pose = load_grasp_pose(path)
            return pose.editor_pose and np.allclose(pose.object_size, size, atol=1e-8, rtol=0)

        # Prefer a pose that matches the current object, so a stale default file
        # left over from an older object size cannot silently drive the grasp.
        for candidate in (source, PROJECT_DIR / "grasp_poses/ftp_right_migrated.json"):
            try:
                if candidate.is_file() and compatible(candidate):
                    return [(
                        candidate,
                        None,
                        np.zeros(3),
                        0.0,
                        float(self.cfg.approach_thumb_yaw),
                    )]
            except (OSError, ValueError, KeyError, TypeError):
                continue
        candidate = latest_migrated_pose(source, compatible)
        if candidate is None:
            raise FileNotFoundError("No compatible right-hand editor pose found; save one with scripts/hand_grasp_editor.py or set task.grasp_pose explicitly")
        return [(
            candidate,
            None,
            np.zeros(3),
            0.0,
            float(self.cfg.approach_thumb_yaw),
        )]

    def _load_pose_candidates(self):
        """Load and validate every candidate before the task starts moving."""
        candidates = []
        expected_joints = {self.motion.names[i] for i in self.motion.hand}
        actual_size = 2 * self.motion.model.geom("object_geom").size
        for (
            path,
            max_rotation_error_deg,
            world_position_offset,
            selection_bias,
            approach_thumb_yaw,
        ) in self._pose_specs():
            source_side = self.cfg.get("teaching_side", "right")
            pose = load_grasp_pose(path, side=source_side)
            if self.cfg.get("grasp_side", "right") == "left" and source_side == "right":
                pose = pose.for_left_hand()
            if pose.editor_pose and set(pose.open_fingers) != expected_joints:
                raise ValueError(f"Editor pose must contain the six active hand joints: {path}")
            if not np.allclose(pose.object_size, actual_size, atol=1e-8, rtol=0):
                raise ValueError(f"Saved grasp object size does not match the scene object: {path}")
            if max_rotation_error_deg is not None and (
                not np.isfinite(max_rotation_error_deg) or max_rotation_error_deg < 0
            ):
                raise ValueError(f"Pose rotation limit must be finite and non-negative: {path}")
            candidates.append(
                (
                    Path(path),
                    pose,
                    max_rotation_error_deg,
                    world_position_offset,
                    selection_bias,
                    approach_thumb_yaw,
                )
            )
        return candidates

    def _candidate_grasps(self, state, pose, world_position_offset):
        """Transform saved grasps by the cuboid's local-axis half-turns."""
        configured = self.cfg.get("symmetry_candidates_deg")
        if configured is None:
            base = float(self.cfg.symmetry_angle_deg)
            angles = (base, base + 180.0)
        else:
            angles = tuple(float(value) for value in configured)
            if not angles:
                raise ValueError("task.symmetry_candidates_deg must not be empty")
        if any(not np.isfinite(angle) or angle % 180.0 != 0.0 for angle in angles):
            raise ValueError("Grasp symmetry candidates must be finite multiples of 180 degrees")
        object_quaternion = self._grasp_object_quaternion(state.object_quaternion)
        symmetries = cuboid_symmetries(angles, self.cfg.get('symmetry_flip_axes', []))
        retreat = float(self.cfg.get('grasp_object_x_retreat_m', 0.0))
        if not np.isfinite(retreat) or retreat < 0:
            raise ValueError('task.grasp_object_x_retreat_m must be finite and non-negative')
        retreat_offset = np.zeros(3)
        if retreat:
            object_x = quat_matrix(object_quaternion)[:, 0]
            toward_robot = self.motion.data.body('pelvis').xpos - state.object_position
            sign = 1.0 if np.dot(object_x, toward_robot) >= 0 else -1.0
            # Keep the physical displacement identical for both grasp symmetries.
            retreat_offset = sign * retreat * object_x
        for axis, angle, symmetry_quaternion in symmetries:
            object_q = quaternion_multiply(object_quaternion, symmetry_quaternion)
            position = (
                state.object_position
                + quat_matrix(object_q) @ pose.wrist_position_in_object
                + world_position_offset
                + retreat_offset
            )
            height_offset = float(self.cfg.get("grasp_height_offset_m", 0.0))
            if not np.isfinite(height_offset) or not 0.0 <= height_offset <= 0.05:
                raise ValueError("task.grasp_height_offset_m must be between 0 and 0.05 metres")
            position[2] += height_offset
            rotation = quat_matrix(quaternion_multiply(object_q, pose.wrist_quaternion_in_object))
            yield axis, angle % 360.0, position, rotation

    def _initial_grasp_rotation(self):
        """The robot's initial grasp orientation, which both candidates are compared to."""
        rotation = self.cfg.get("initial_rotation")
        if rotation is None:
            return None
        matrix = np.asarray(rotation, dtype=float)
        if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
            raise ValueError("task.initial_rotation must be a finite 3x3 matrix")
        return matrix

    def _turn_hand_outward(self, rotation, thumb_yaw):
        """Turn about the unchanged wrist target, choosing the outward thumb side."""
        if thumb_yaw not in self.thumb_vectors:
            model = self.motion.model
            data = self.motion.ik.data
            data.qpos[:] = model.qpos0
            low, high = model.joint("right_thumb_1_joint").range
            data.joint("right_thumb_1_joint").qpos[0] = np.clip(thumb_yaw, low, high)
            mujoco.mj_kinematics(model, data)
            site = data.site("grasp_site")
            self.thumb_vectors[thumb_yaw] = site.xmat.reshape(3, 3).T @ (
                data.body("right_thumb_4").xpos - site.xpos
            )
        # The fixed-base workbench faces -X, so the robot's right side is -Y.
        options = self.outward_hand_yaw_rotations @ rotation
        index = int(np.argmin((options @ self.thumb_vectors[thumb_yaw])[:, 1]))
        offset = self.outward_hand_yaw_deg if index else -self.outward_hand_yaw_deg
        return options[index], offset

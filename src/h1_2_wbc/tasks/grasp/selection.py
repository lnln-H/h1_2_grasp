"""Rank grasp templates and coordinate cuRobo and MuJoCo preflight."""

import numpy as np
from scipy.spatial.transform import Rotation
from .errors import NoGraspCandidate


class GraspSelectionMixin:
    def _select_saved_pose(self, state, *, verbose=True):
        if self.failed_grasp_rotation is not None:
            try:
                self._select_grasp_backends(state, verbose=verbose, opposite_only=True)
                return
            except NoGraspCandidate:
                if verbose:
                    print("Opposite-side retry has no safe candidate; checking all grasp branches", flush=True)
        self._select_grasp_backends(state, verbose=verbose)

    def _select_grasp_backends(self, state, *, verbose, opposite_only=False):
        use_curobo = self.curobo_ik is not None
        try:
            self._select_pose_with_yaw_fallback(
                state, use_curobo=use_curobo, verbose=verbose, opposite_only=opposite_only,
            )
        except NoGraspCandidate:
            if not use_curobo or not self.cfg.curobo_preflight_fallback:
                raise
            if verbose:
                self.curobo_fallback_events.append({
                    "attempt": len(self.vision_retry_events) + 1,
                    "time_s": float(state.time),
                })
                print("cuRobo: no feasible grasp across all templates; checking MuJoCo IK", flush=True)
            self._select_pose_with_yaw_fallback(
                state, use_curobo=False, verbose=verbose, opposite_only=opposite_only,
            )

    def _select_pose_with_yaw_fallback(self, state, *, use_curobo, verbose, opposite_only=False):
        try:
            self._select_pose_with_ik(state, use_curobo=use_curobo, verbose=verbose, opposite_only=opposite_only)
        except NoGraspCandidate:
            if self.outward_hand_yaw_rotations is None:
                raise
            self._select_pose_with_ik(
                state, use_curobo=use_curobo, verbose=verbose, turn_hand=True, opposite_only=opposite_only,
            )

    def _select_pose_with_ik(self, state, *, use_curobo, verbose, turn_hand=False, opposite_only=False):
        """Pick an IK-reachable pose with a collision-free whole-hand approach.

        Every saved pose contributes both of the object's 180-degree symmetric
        grasps. Thumb position in world Y is reported for diagnosis only; it
        does not remove either symmetry branch from consideration.
        """
        reference = self._initial_grasp_rotation()
        if reference is None:
            reference = self.motion.data.site("grasp_site").xmat.reshape(3, 3)
        reference_position = self.motion.data.site("grasp_site").xpos.copy()
        position_weight = float(self.cfg.get("pose_selection_position_weight", 0.0))
        ik_quality_weight = float(self.cfg.get("pose_selection_ik_quality_weight", 0.25))
        ik_position_tolerance = float(self.cfg.pose_selection_ik_position_tolerance)
        ik_orientation_tolerance = np.deg2rad(
            float(self.cfg.pose_selection_ik_orientation_tolerance_deg)
        )
        minimum_hand_clearance = float(self.cfg.pose_selection_min_hand_object_clearance)
        fallback_clearance = self.cfg.get("pose_selection_fallback_hand_clearance")
        if fallback_clearance is not None:
            fallback_clearance = float(fallback_clearance)
            if not 0 < fallback_clearance <= minimum_hand_clearance:
                raise ValueError("Grasp fallback clearance must be positive and no greater than the strict clearance")
        precontact_height = float(self.cfg.pose_selection_thumb_precontact_height)
        path_samples = int(self.cfg.pose_selection_path_samples)
        if not np.isfinite(position_weight) or position_weight < 0:
            raise ValueError("task.pose_selection_position_weight must be finite and non-negative")
        if not np.isfinite(ik_quality_weight) or ik_quality_weight < 0:
            raise ValueError("task.pose_selection_ik_quality_weight must be finite and non-negative")
        if (
            not np.isfinite(ik_position_tolerance)
            or ik_position_tolerance <= 0
            or not np.isfinite(ik_orientation_tolerance)
            or ik_orientation_tolerance <= 0
            or not np.isfinite(minimum_hand_clearance)
            or minimum_hand_clearance < 0
            or not np.isfinite(precontact_height)
            or precontact_height <= 0
            or path_samples < 2
        ):
            raise ValueError("Task pose-selection IK/path settings are invalid")
        candidates = []
        diagnostics = []
        for (
            path,
            pose,
            max_rotation_error_deg,
            world_position_offset,
            selection_bias,
            approach_thumb_yaw,
        ) in self.saved_pose_candidates:
            for angle, position, rotation in self._candidate_grasps(
                state,
                pose,
                world_position_offset,
            ):
                hand_yaw_offset = 0.0
                if turn_hand:
                    rotation, hand_yaw_offset = self._turn_hand_outward(rotation, approach_thumb_yaw)
                if opposite_only and Rotation.from_matrix(
                    self.failed_grasp_rotation.T @ rotation
                ).magnitude() <= np.pi / 2:
                    continue
                rotation_error = Rotation.from_matrix(reference.T @ rotation).magnitude()
                position_error = np.linalg.norm(position - reference_position)
                score = rotation_error + position_weight * position_error
                within_limit = (
                    not self.cfg.get("enforce_initial_rotation_gate", True)
                    or max_rotation_error_deg is None
                    or np.degrees(rotation_error) <= max_rotation_error_deg
                )
                (
                    reachable,
                    ik_position_error,
                    ik_rotation_error,
                    thumb_outward_margin,
                    thumb_path_clearance,
                    hand_path_clearance,
                    arm_plan,
                ) = self._candidate_ik_reachable(
                    position,
                    rotation,
                    approach_thumb_yaw,
                    state,
                    use_curobo=use_curobo,
                )
                path_safe = hand_path_clearance >= minimum_hand_clearance
                diagnostics.append({
                    "template": path.name,
                    "ik_backend": "curobo" if use_curobo else "mujoco",
                    "symmetry_deg": angle,
                    "opposite_retry": opposite_only,
                    "hand_yaw_offset_deg": hand_yaw_offset,
                    "rotation_deg": float(np.degrees(rotation_error)),
                    "rotation_limit_deg": max_rotation_error_deg,
                    "ik_reachable": bool(reachable),
                    "ik_position_error_m": float(ik_position_error) if np.isfinite(ik_position_error) else None,
                    "ik_orientation_error_deg": float(np.degrees(ik_rotation_error)) if np.isfinite(ik_rotation_error) else None,
                    "hand_clearance_m": float(hand_path_clearance) if np.isfinite(hand_path_clearance) else None,
                    "curobo_path": arm_plan[1] if use_curobo and arm_plan is not None else None,
                    "strict_pass": bool(within_limit and reachable and path_safe),
                    "fallback_pass": bool(
                        fallback_clearance is not None
                        and reachable
                        and hand_path_clearance >= fallback_clearance
                    ),
                })
                ik_quality = (
                    ik_position_error / ik_position_tolerance
                    + ik_rotation_error / ik_orientation_tolerance
                )
                selection_score = score + ik_quality_weight * ik_quality + selection_bias
                candidates.append(
                    (
                        within_limit,
                        reachable,
                        path_safe,
                        selection_score,
                        score,
                        rotation_error,
                        position_error,
                        ik_position_error,
                        ik_rotation_error,
                        thumb_outward_margin,
                        thumb_path_clearance,
                        hand_path_clearance,
                        path,
                        pose,
                        angle,
                        position,
                        rotation,
                        approach_thumb_yaw,
                        arm_plan,
                        hand_yaw_offset,
                    )
                )
                if verbose:
                    print(
                        "grasp candidate: "
                        f"file={path.name}, symmetry={angle:g} deg, "
                        f"hand_yaw_offset={hand_yaw_offset:+g} deg, "
                        f"reachable={reachable}, within_rotation_limit={within_limit}, "
                        f"ik_error={ik_position_error:.3f} m/"
                        f"{np.degrees(ik_rotation_error):.1f} deg, "
                        f"thumb_path_clearance={thumb_path_clearance:.3f} m, "
                        f"hand_path_clearance={hand_path_clearance:.3f} m, "
                        f"score={selection_score:.3f}",
                        flush=True,
                    )
        if verbose:
            attempt = len(self.vision_retry_events) + 1
            self.grasp_candidate_diagnostics.extend(dict(row, attempt=attempt) for row in diagnostics)
        safe_reachable = [
            candidate
            for candidate in candidates
            if candidate[0] and candidate[1] and candidate[2]
        ]
        if not safe_reachable:
            safe_reachable = [
                candidate for candidate, diagnostic in zip(candidates, diagnostics)
                if diagnostic["fallback_pass"]
            ]
        if not safe_reachable:
            raise NoGraspCandidate(
                "No grasp candidate passed wrist rotation, IK, and whole-hand path checks"
            )
        selected = min(
            safe_reachable,
            key=lambda candidate: (
                candidate[3],  # total orientation/IK/pose-priority score
                candidate[5],  # full end-effector rotation error
                candidate[7],  # IK position residual
                candidate[8],  # IK orientation residual
            ),
        )
        (
            _,
            ik_reachable,
            path_safe,
            selection_score,
            score,
            rotation_error,
            position_error,
            ik_position_error,
            ik_rotation_error,
            thumb_outward_margin,
            thumb_path_clearance,
            hand_path_clearance,
            path,
            pose,
            angle,
            position,
            rotation,
            approach_thumb_yaw,
            self.saved_arm_plan,
            self.grasp_hand_yaw_offset_deg,
        ) = selected
        self.pose_path = path
        self.grasp_ik_backend = "curobo" if use_curobo else "mujoco"
        self.saved_pose = pose
        self.grasp = position
        self.grasp_rotation = rotation
        self.symmetry_angle = angle
        self.pose_selection_score = float(score)
        self.pose_selection_reachability_score = float(selection_score)
        self.pose_rotation_error_deg = float(np.degrees(rotation_error))
        self.pose_travel_m = float(position_error)
        self.pose_ik_reachable = bool(ik_reachable)
        self.pose_ik_position_error_m = float(ik_position_error)
        self.pose_ik_rotation_error_deg = float(np.degrees(ik_rotation_error))
        self.pose_thumb_outward_margin_m = float(thumb_outward_margin)
        self.pose_thumb_path_clearance_m = float(thumb_path_clearance)
        self.pose_hand_path_clearance_m = float(hand_path_clearance)
        self.pose_approach_thumb_yaw = float(approach_thumb_yaw)

        # Straighten the four fingers and hold the candidate-specific thumb yaw
        # throughout transit, descent, and closure. Only finger flexion closes
        # at the object, so the thumb cannot sweep sideways into the block.
        motion = self.motion
        self.approach_fingers = {
            motion.names[i]: float(motion.model.jnt_range[motion.jids[i], 0])
            for i in motion.hand
        }
        thumb_yaw_name = "right_thumb_1_joint"
        thumb_yaw_index = motion.names.index(thumb_yaw_name)
        self.approach_fingers[thumb_yaw_name] = float(
            np.clip(
                approach_thumb_yaw,
                *motion.model.jnt_range[motion.jids[thumb_yaw_index]],
            )
        )
        self.closed_fingers = dict(pose.closed_fingers)
        self.closed_fingers[thumb_yaw_name] = self.approach_fingers[thumb_yaw_name]
        if verbose:
            print(
                "grasp pose selected: "
                f"file={path}, symmetry={angle:g} deg, score={score:.3f}/{selection_score:.3f}, "
                f"rotation_error={np.degrees(rotation_error):.1f} deg, "
                f"travel={position_error:.3f} m, ik_reachable={ik_reachable}, "
                f"ik_error={ik_position_error:.3f} m/{np.degrees(ik_rotation_error):.1f} deg, "
                f"thumb_outward_margin={thumb_outward_margin:.3f} m, "
                f"thumb_path_clearance={thumb_path_clearance:.3f} m, "
                f"hand_path_clearance={hand_path_clearance:.3f} m",
                flush=True,
            )

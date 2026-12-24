"""Rank grasp templates and coordinate cuRobo and MuJoCo preflight."""

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from .errors import NoGraspCandidate
from .geometry import inward_grasp_target
from .hand_targets import override_hand_targets


def mirrored_left_hand_rotation(motion):
    """Compute right grasp-site orientation for the measured mirrored left arm.

    Reflection is in the robot's sagittal plane. The model's matching joint
    axes require signs +,-,-,+,-,+,- for pitch, roll, yaw, elbow and wrist.
    Only private FK data are changed; no joint target is sent.
    """
    data = mujoco.MjData(motion.model)
    data.qpos[:] = motion.data.qpos
    for joint, sign in (("shoulder_pitch", 1), ("shoulder_roll", -1),
                        ("shoulder_yaw", -1), ("elbow", 1),
                        ("wrist_roll", -1), ("wrist_pitch", 1), ("wrist_yaw", -1)):
        left = motion.model.joint(f'left_{joint}_joint').qposadr[0]
        right = motion.model.joint(f'right_{joint}_joint').qposadr[0]
        data.qpos[right] = sign * data.qpos[left]
    mujoco.mj_forward(motion.model, data)
    return data.site('grasp_site').xmat.reshape(3, 3).copy()


def grasp_rank_key(candidate):
    """Prefer smallest world-Z heading difference among eligible candidates."""
    return (candidate[27], not candidate[21], candidate[24], candidate[3],
            candidate[7], candidate[8])


def world_z_yaw(rotation):
    """World heading of the grasp frame's +X axis, or None when vertical."""
    rotation = np.asarray(rotation, dtype=float)
    x, y = float(rotation[0, 0]), float(rotation[1, 0])
    if not np.isfinite([x, y]).all() or np.hypot(x, y) < 1e-8:
        return None
    return float(np.arctan2(y, x))


def world_z_rotation_difference(reference, target):
    """Absolute shortest world-Z heading difference; undefined is infinity."""
    a, b = world_z_yaw(reference), world_z_yaw(target)
    if a is None or b is None:
        return float('inf')
    return float(abs(np.arctan2(np.sin(b - a), np.cos(b - a))))


class GraspSelectionMixin:
    def _candidate_joint_costs(self, arm_plan, reference_qpos):
        """Soft ranking costs from solved joints; no new admissibility gates."""
        if arm_plan is None or not getattr(self.motion.ik, 'native_constraints_only', False):
            return 0.0, 0.0, 0.0
        ik = self.motion.ik
        solution = np.asarray(arm_plan[0])[-1]
        span = ik.solver.high - ik.solver.low
        travel = np.abs(solution - reference_qpos[ik.qadr]) / span
        # Mean travel plus the largest single-joint excursion discourages
        # concentrating a large posture change in one shoulder/wrist joint.
        motion_cost = float(np.mean(travel) + np.max(travel))
        lower = getattr(ik, 'ranking_low', ik.solver.low)
        upper = getattr(ik, 'ranking_high', ik.solver.high)
        limit_span = np.maximum(upper - lower, 1e-12)
        excess = np.maximum(lower - solution, 0.) + np.maximum(solution - upper, 0.)
        violation_cost = float(np.sum(excess / limit_span))
        margin = np.minimum(solution - lower, upper - solution) / limit_span
        # Smooth, finite penalty inside the outer 10% of each joint range.
        proximity = np.maximum(0.0, 1.0 - margin / 0.1)
        limit_cost = float(np.mean(proximity ** 2))
        return motion_cost, limit_cost, violation_cost

    def _select_saved_pose(self, state, *, verbose=True):
        verbose = verbose and not getattr(self, 'compact_log', False)
        self.selected_above_object = None
        mode = self.cfg.get('grasp_selection_mode', 'ik_preflight')
        if mode == 'rotation_only':
            self._select_pose_by_full_rotation(state, verbose=verbose)
            return
        if mode != 'ik_preflight':
            raise ValueError(f'Unknown grasp_selection_mode: {mode}')
        if self.failed_grasp_rotation is not None:
            try:
                self._select_grasp_backends(state, verbose=verbose, opposite_only=True)
                confirm = getattr(self, '_confirm_selected_pregrasp', None)
                if confirm is not None:
                    confirm(state)
                return
            except NoGraspCandidate:
                if verbose:
                    print("Opposite-side retry has no safe candidate; checking all grasp branches", flush=True)
        self._select_grasp_backends(state, verbose=verbose)
        confirm = getattr(self, '_confirm_selected_pregrasp', None)
        if confirm is not None:
            confirm(state)

    def _select_pose_by_full_rotation(self, state, *, verbose=True):
        """Select the smallest 3-D rotation without endpoint IK preflight."""
        if self.motion.ik_method != 'foot_cartesian':
            raise ValueError('rotation_only grasp selection requires foot_cartesian IK')
        reference = getattr(self, 'observation_reference_rotation', None)
        if reference is None:
            reference = self.motion.data.site('grasp_site').xmat.reshape(3, 3).copy()
        reference_position = self.motion.data.site('grasp_site').xpos.copy()
        candidates = []
        for path, pose, _, offset, _, thumb in self.saved_pose_candidates:
            thumb = float(self.cfg.get('grasp_hand_open_targets_rad', {}).get(self.motion.side + '_thumb_1_joint', thumb))
            for axis, angle, position, rotation in self._candidate_grasps(state, pose, offset):
                position = np.asarray(position, dtype=float)
                rotation = np.asarray(rotation, dtype=float)
                if position.shape != (3,) or rotation.shape != (3, 3) or not np.isfinite(position).all() or not np.isfinite(rotation).all():
                    raise ValueError('Grasp candidate pose must be finite')
                reference_position_for_pregrasp = position.copy()
                distance = float(self.cfg.get('grasp_face_approach_m', 0.0))
                if distance:
                    position = inward_grasp_target(position, state.object_position,
                        self._grasp_object_quaternion(state.object_quaternion), distance)
                rotation_error = float(Rotation.from_matrix(reference.T @ rotation).magnitude())
                candidates.append((rotation_error, path, pose, axis, angle, position,
                                   rotation, thumb, reference_position_for_pregrasp))
        if not candidates:
            raise NoGraspCandidate('No finite grasp candidate for rotation-only selection')
        error, path, pose, axis, angle, position, rotation, thumb, pre_reference = min(
            candidates, key=lambda candidate: candidate[0])
        self.pose_path, self.saved_pose = path, pose
        self.grasp, self.grasp_rotation = position.copy(), rotation.copy()
        self.pregrasp_reference_position = pre_reference
        self.symmetry_axis, self.symmetry_angle = axis, angle
        self.pose_rotation_error_deg = float(np.degrees(error))
        self.pose_selection_score = error
        self.pose_selection_reachability_score = None
        self.pose_travel_m = float(np.linalg.norm(position - reference_position))
        self.pose_ik_reachable = self.pose_ik_converged = None
        self.pose_ik_position_error_m = self.pose_ik_rotation_error_deg = None
        self.pose_thumb_outward_margin_m = self.pose_thumb_path_clearance_m = None
        self.pose_hand_path_clearance_m = None
        self.pose_joint_motion_cost = self.pose_joint_limit_cost = None
        self.pose_joint_limit_violation_cost = self.pose_camera_side_dot = None
        self.pose_world_z_yaw_error_deg = None
        self.grasp_hand_yaw_offset_deg = 0.0
        self.grasp_ik_backend = 'not_evaluated'
        self.saved_arm_plan = None
        self.pregrasp_rotation = rotation.copy()
        taught_pregrasp = pose.pregrasp_for(position, rotation)
        if taught_pregrasp is not None:
            self.selected_above_object, self.pregrasp_rotation = taught_pregrasp
        self.pose_approach_thumb_yaw = thumb
        self._set_selected_hand_targets(pose, thumb)
        self.grasp_candidate_diagnostics.extend({
            'template': item[1].name, 'symmetry_axis': item[3], 'symmetry_deg': item[4],
            'rotation_deg': float(np.degrees(item[0])), 'ik_checked': False,
        } for item in candidates)
        if verbose:
            print(f'grasp pose selected: mode=rotation_only, file={path}, '
                  f'symmetry_axis={axis}, symmetry={angle:g} deg, '
                  f'rotation_error={np.degrees(error):.1f} deg; '
                  'candidate IK and pregrasp IK not checked', flush=True)

    def _set_selected_hand_targets(self, pose, approach_thumb_yaw):
        motion = self.motion
        self.approach_fingers = {
            motion.names[i]: float(motion.model.jnt_range[motion.jids[i], 0])
            for i in motion.hand
        }
        thumb_yaw_name = motion.side + '_thumb_1_joint'
        thumb_yaw_index = motion.names.index(thumb_yaw_name)
        self.approach_fingers[thumb_yaw_name] = float(np.clip(
            approach_thumb_yaw, *motion.model.jnt_range[motion.jids[thumb_yaw_index]]))
        self.closed_fingers = dict(pose.closed_fingers)
        self.closed_fingers[thumb_yaw_name] = self.approach_fingers[thumb_yaw_name]
        self.approach_fingers = override_hand_targets(
            motion, self.approach_fingers, self.cfg.get('grasp_hand_open_targets_rad', {}))
        self.closed_fingers = override_hand_targets(
            motion, self.closed_fingers, self.cfg.get('grasp_hand_closed_targets_rad', {}))

    def _select_grasp_backends(self, state, *, verbose, opposite_only=False):
        use_curobo = self.curobo_ik is not None and not getattr(self.motion.ik, 'native_constraints_only', False)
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

        Each saved pose contributes the configured object-local symmetries.
        Thumb position in world Y is reported for diagnosis only; it
        does not remove either symmetry branch from consideration.
        """
        native = not use_curobo and getattr(self.motion.ik, "native_constraints_only", False)
        backend_name = "upper_body" if native else ("curobo" if use_curobo else "mujoco")
        reference = getattr(self, 'observation_reference_rotation', None)
        if reference is None:
            reference = self._initial_grasp_rotation()
        if reference is None:
            reference = self.motion.data.site("grasp_site").xmat.reshape(3, 3)
        reference_position = self.motion.data.site("grasp_site").xpos.copy()
        reference_qpos = self.motion.data.qpos.copy()
        joint_motion_weight = float(self.cfg.get('pose_selection_joint_motion_weight', 1.0))
        joint_limit_weight = float(self.cfg.get('pose_selection_joint_limit_weight', 2.0))
        position_weight = float(self.cfg.get("pose_selection_position_weight", 0.0))
        ik_quality_weight = float(self.cfg.get("pose_selection_ik_quality_weight", 0.25))
        ik_position_tolerance = float(self.cfg.pose_selection_ik_position_tolerance)
        ik_orientation_tolerance = np.deg2rad(
            float(self.cfg.pose_selection_ik_orientation_tolerance_deg)
        )
        minimum_hand_clearance = float(self.cfg.pose_selection_min_hand_object_clearance)
        fallback_clearance = self.cfg.get("pose_selection_fallback_hand_clearance")
        if fallback_clearance is not None and not native:
            fallback_clearance = float(fallback_clearance)
            if not 0 < fallback_clearance <= minimum_hand_clearance:
                raise ValueError("Grasp fallback clearance must be positive and no greater than the strict clearance")
        precontact_height = float(self.cfg.pose_selection_thumb_precontact_height)
        path_samples = int(self.cfg.pose_selection_path_samples)
        if native:
            ik_position_tolerance = float(self.motion.ik.settings.solve_endpoint_position_tolerance)
            ik_orientation_tolerance = float(self.motion.ik.settings.solve_endpoint_orientation_tolerance)
            minimum_hand_clearance = 0.0
            fallback_clearance = None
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
            or (not native and (
                not np.isfinite(precontact_height) or precontact_height <= 0 or path_samples < 2
            ))
        ):
            raise ValueError("Task pose-selection IK/path settings are invalid")
        candidates = []
        diagnostics = []
        endpoint_first = native and hasattr(self, '_candidate_grasp_endpoint_reachable')
        check_candidate = self._candidate_grasp_endpoint_reachable if endpoint_first else self._candidate_ik_reachable
        for (
            path,
            pose,
            max_rotation_error_deg,
            world_position_offset,
            selection_bias,
            approach_thumb_yaw,
        ) in self.saved_pose_candidates:
            approach_thumb_yaw = float(self.cfg.get('grasp_hand_open_targets_rad', {}).get(
                'right_thumb_1_joint', approach_thumb_yaw))
            for symmetry_axis, angle, position, rotation in self._candidate_grasps(
                state,
                pose,
                world_position_offset,
            ):
                pregrasp_reference_position = np.asarray(position).copy()
                face_approach = float(self.cfg.get('grasp_face_approach_m', 0.0))
                if face_approach:
                    position = inward_grasp_target(
                        position, state.object_position,
                        self._grasp_object_quaternion(state.object_quaternion), face_approach)
                hand_yaw_offset = 0.0
                if turn_hand:
                    rotation, hand_yaw_offset = self._turn_hand_outward(rotation, approach_thumb_yaw)
                taught_pregrasp = pose.pregrasp_for(position, rotation)
                camera_side_dot = 0.0
                camera_position = getattr(self, 'planning_camera_position', None)
                if taught_pregrasp is not None and camera_position is not None:
                    camera_side_dot = float(np.dot(taught_pregrasp[0] - position,
                                                   camera_position - state.object_position))
                if opposite_only and Rotation.from_matrix(
                    self.failed_grasp_rotation.T @ rotation
                ).magnitude() <= np.pi / 2:
                    continue
                rotation_error = Rotation.from_matrix(reference.T @ rotation).magnitude()
                yaw_error = world_z_rotation_difference(reference, rotation)
                position_error = np.linalg.norm(position - reference_position)
                score = rotation_error + position_weight * position_error
                within_limit = (
                    native or not self.cfg.get("enforce_initial_rotation_gate", True)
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
                ) = check_candidate(
                    position,
                    rotation,
                    approach_thumb_yaw,
                    state,
                    use_curobo=use_curobo,
                    **({'pregrasp_reference_position': pregrasp_reference_position} if face_approach else {}),
                    **({'above_target': taught_pregrasp[0], 'above_rotation': taught_pregrasp[1]}
                       if taught_pregrasp is not None else {}),
                )
                path_safe = native or hand_path_clearance >= minimum_hand_clearance
                converged = bool(getattr(self, 'last_candidate_ik_converged', True)) if native else bool(reachable)
                joint_motion_cost, joint_limit_cost, joint_violation_cost = self._candidate_joint_costs(arm_plan, reference_qpos)
                diagnostics.append({
                    "template": path.name,
                    "ik_backend": backend_name,
                    "constraint_policy": "upper_body_native" if native else "legacy",
                    "hand_path_checks_applied": not native,
                    "selection_phase": "grasp_endpoint" if endpoint_first else "full_approach",
                    "ik_failure": getattr(self, "last_candidate_ik_failure", None),
                    "native_ik_converged": getattr(self, "last_candidate_ik_converged", None) if native else None,
                    "accepted_unconverged": bool(native and reachable and not
                        getattr(self, "last_candidate_ik_converged", True)),
                    "symmetry_deg": angle,
                    "symmetry_axis": symmetry_axis,
                    "camera_side_dot_m2": camera_side_dot,
                    "opposite_retry": opposite_only,
                    "hand_yaw_offset_deg": hand_yaw_offset,
                    "rotation_deg": float(np.degrees(rotation_error)),
                    "world_z_yaw_error_deg": float(np.degrees(yaw_error)) if np.isfinite(yaw_error) else None,
                    "rotation_limit_deg": max_rotation_error_deg,
                    "ik_reachable": bool(reachable),
                    "ik_position_error_m": float(ik_position_error) if np.isfinite(ik_position_error) else None,
                    "ik_orientation_error_deg": float(np.degrees(ik_rotation_error)) if np.isfinite(ik_rotation_error) else None,
                    "hand_clearance_m": float(hand_path_clearance) if np.isfinite(hand_path_clearance) else None,
                    "curobo_path": arm_plan[1] if use_curobo and arm_plan is not None else None,
                    "strict_pass": bool(within_limit and reachable and path_safe),
                    "ranking_converged": converged,
                    "joint_motion_cost": joint_motion_cost,
                    "joint_limit_cost": joint_limit_cost,
                    "joint_limit_violation_cost": joint_violation_cost,
                    "joint_motion_score": joint_motion_weight * joint_motion_cost,
                    "joint_limit_score": joint_limit_weight * joint_limit_cost,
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
                selection_score = (score + ik_quality_weight * ik_quality + selection_bias
                                   + joint_motion_weight * joint_motion_cost
                                   + joint_limit_weight * joint_limit_cost)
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
                        pregrasp_reference_position,
                        converged,
                        joint_motion_cost,
                        joint_limit_cost,
                        joint_violation_cost,
                        symmetry_axis,
                        camera_side_dot,
                        yaw_error,
                    )
                )
                if verbose:
                    print(
                        "grasp candidate: "
                        f"file={path.name}, symmetry_axis={symmetry_axis}, symmetry={angle:g} deg, "
                        f"hand_yaw_offset={hand_yaw_offset:+g} deg, "
                        f"world_z_yaw_error={np.degrees(yaw_error):.1f} deg, "
                        f"reachable={reachable}, within_rotation_limit={within_limit}, "
                        f"ik_error={ik_position_error:.3f} m/"
                        f"{np.degrees(ik_rotation_error):.1f} deg, "
                        f"thumb_path_clearance={thumb_path_clearance:.3f} m, "
                        f"hand_path_clearance={hand_path_clearance:.3f} m, "
                        f"converged={converged}, joint_motion={joint_motion_cost:.3f}, "
                        f"joint_limit={joint_limit_cost:.3f}, "
                        f"limit_excess={joint_violation_cost:.5f}, "
                        f"camera_side_dot_m2={camera_side_dot:.6f}, "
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
                "No grasp candidate met UpperBodyIK convergence requirements" if native else
                "No grasp candidate passed wrist rotation, IK, and whole-hand path checks"
            )
        selected = min(safe_reachable, key=lambda candidate: (
            candidate[26] < 0.0, not candidate[21], candidate[24],
            candidate[3], candidate[5], candidate[7], candidate[8],
        ))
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
            self.pregrasp_reference_position,
            self.pose_ik_converged,
            self.pose_joint_motion_cost,
            self.pose_joint_limit_cost,
            self.pose_joint_limit_violation_cost,
            self.symmetry_axis,
            self.pose_camera_side_dot,
            yaw_error,
        ) = selected
        self.pose_path = path
        self.grasp_ik_backend = backend_name
        self.saved_pose = pose
        self.grasp = position
        self.grasp_rotation = rotation
        taught_pregrasp = pose.pregrasp_for(position, rotation)
        self.pregrasp_rotation = rotation
        if taught_pregrasp is not None:
            self.selected_above_object, self.pregrasp_rotation = taught_pregrasp
        self.symmetry_angle = angle
        self.pose_selection_score = float(score)
        self.pose_selection_reachability_score = float(selection_score)
        self.pose_rotation_error_deg = float(np.degrees(rotation_error))
        self.pose_world_z_yaw_error_deg = float(np.degrees(yaw_error))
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
        self._set_selected_hand_targets(pose, approach_thumb_yaw)
        if verbose:
            print(
                "grasp pose selected: "
                f"file={path}, symmetry_axis={self.symmetry_axis}, symmetry={angle:g} deg, score={score:.3f}/{selection_score:.3f}, "
                f"rotation_error={np.degrees(rotation_error):.1f} deg, "
                f"world_z_yaw_error={np.degrees(yaw_error):.1f} deg, "
                f"travel={position_error:.3f} m, ik_reachable={ik_reachable}, "
                f"ik_error={ik_position_error:.3f} m/{np.degrees(ik_rotation_error):.1f} deg, "
                f"converged={self.pose_ik_converged}, joint_motion={self.pose_joint_motion_cost:.3f}, "
                f"joint_limit={self.pose_joint_limit_cost:.3f}, "
                f"limit_excess={self.pose_joint_limit_violation_cost:.5f}, "
                f"camera_side_dot_m2={self.pose_camera_side_dot:.6f}, "
                f"thumb_outward_margin={thumb_outward_margin:.3f} m, "
                f"thumb_path_clearance={thumb_path_clearance:.3f} m, "
                f"hand_path_clearance={hand_path_clearance:.3f} m",
                flush=True,
            )

"""Solve arm endpoints and validate approach and lift paths."""

import mujoco
import numpy as np
from h1_2_wbc.planning.grasp.geometry import above_object_target
from h1_2_wbc.planning.grasp.hand_targets import override_hand_targets


class GraspPlanningMixin:
    def _candidate_ik_reachable(
        self,
        grasp_position,
        grasp_rotation,
        approach_thumb_yaw,
        state,
        *,
        use_curobo,
        grasp_only=False,
        above_target=None,
        above_rotation=None,
        final_grasp_endpoint=None,
        pregrasp_reference_position=None,
    ):
        """Preflight poses and the open-hand approach path."""
        motion = self.motion
        qpos = motion.data.qpos.copy()
        address = motion.model.joint("object_free").qposadr[0]
        qpos[address : address + 3] = state.object_position
        qpos[address + 3 : address + 7] = state.object_quaternion
        direct = self.cfg.get("vision_direct_approach", False) and self.vision_localization
        if not direct and (use_curobo or self.config.controller.standing.enabled):
            initial_arm = getattr(self, "vision_initial_arm", motion.settings.initial_arm)
            for name, value in initial_arm.items():
                qpos[motion.qadr[motion.names.index(name)]] = float(value)
        if not direct:
            for name, value in self.cfg.prepare_arm.items():
                index = motion.names.index(name)
                qpos[motion.qadr[index]] = float(value)
        opened = {motion.names[index]: float(motion.model.jnt_range[motion.jids[index], 0])
                  for index in motion.hand}
        thumb_yaw_index = motion.names.index("right_thumb_1_joint")
        opened['right_thumb_1_joint'] = float(
            np.clip(
                approach_thumb_yaw,
                *motion.model.jnt_range[motion.jids[thumb_yaw_index]],
            )
        )
        opened = override_hand_targets(motion, opened, self.cfg.get('grasp_hand_open_targets_rad', {}))
        for name, value in opened.items():
            qpos[motion.qadr[motion.names.index(name)]] = value
        if grasp_only:
            if use_curobo or not getattr(motion.ik, 'native_constraints_only', False):
                raise ValueError('Endpoint-first grasp selection requires UpperBodyIK')
            return self._solve_native_grasp_endpoint(qpos, grasp_position, grasp_rotation)
        above = np.asarray(above_target).copy() if above_target is not None else above_object_target(
            grasp_position if pregrasp_reference_position is None else pregrasp_reference_position,
            self._grasp_object_quaternion(state.object_quaternion),
            state.object_position,
            clearance=self.cfg.safe_transit_clearance,
            retreat=float(self.cfg.get('above_object_x_retreat_m', 0.0)))
        if use_curobo:
            return self._select_curobo_path(qpos, np.stack((above, grasp_position)), grasp_rotation)
        kwargs = {} if final_grasp_endpoint is None else {'final_endpoint': final_grasp_endpoint}
        return self._check_arm_path(qpos, (above, grasp_position), grasp_rotation,
                                    rotations=None if above_rotation is None else (above_rotation, grasp_rotation),
                                    **kwargs)

    def _candidate_grasp_endpoint_reachable(self, *args, **kwargs):
        return self._candidate_ik_reachable(*args, **kwargs, grasp_only=True)

    def _solve_native_grasp_endpoint(self, qpos, position, rotation):
        """Rank actual grasp IK solutions before computing any pregrasp target."""
        motion, ik = self.motion, self.motion.ik
        self.last_candidate_ik_failure = None
        self.last_candidate_ik_converged = True
        try:
            solution = ik.solve(qpos, position, rotation, 'grasp_site', True, tolerance_stage='grasp')
        except RuntimeError as error:
            self.last_candidate_ik_failure = str(error)
            self.last_candidate_ik_converged = False
            return False, np.inf, np.inf, np.nan, np.inf, np.inf, None
        self.last_candidate_ik_converged = getattr(ik, 'last_solve_converged', True)
        ik.data.qpos[:] = qpos
        ik.data.qpos[ik.qadr] = solution
        mujoco.mj_forward(motion.model, ik.data)
        dp, dr = ik._pose_error(ik.data, position, rotation, 'grasp_site', True)
        plan = (np.asarray(solution)[None, :].copy(), {'phase': 'grasp_endpoint'})
        return True, float(np.linalg.norm(dp)), float(np.linalg.norm(dr)), np.nan, np.inf, np.inf, plan

    def _confirm_selected_pregrasp(self, state):
        """Freeze selected grasp joints, then derive and preflight ABOVE_OBJECT."""
        motion, ik = self.motion, self.motion.ik
        if not getattr(ik, 'native_constraints_only', False):
            return
        if self.saved_arm_plan is None or self.saved_arm_plan[1].get('phase') != 'grasp_endpoint':
            raise RuntimeError('Selected grasp is missing its UpperBodyIK endpoint')
        grasp_endpoint = self.saved_arm_plan[0][0].copy()
        reference_position = getattr(self, 'pregrasp_reference_position', self.grasp)
        selected = getattr(self, 'selected_above_object', None)
        above = np.asarray(selected).copy() if selected is not None else above_object_target(
            reference_position, self._grasp_object_quaternion(state.object_quaternion), state.object_position,
            clearance=self.cfg.safe_transit_clearance,
            retreat=float(self.cfg.get('above_object_x_retreat_m', 0.0)))
        result = self._candidate_ik_reachable(
            self.grasp, self.grasp_rotation, self.pose_approach_thumb_yaw, state,
            use_curobo=False, above_target=above,
            above_rotation=getattr(self, 'pregrasp_rotation', self.grasp_rotation),
            final_grasp_endpoint=grasp_endpoint)
        if not result[0]:
            raise RuntimeError('Selected grasp ABOVE_OBJECT preflight failed: '
                               + str(self.last_candidate_ik_failure or 'IK/path validation failed'))
        self.selected_above_object = above.copy()
        self.saved_arm_plan = result[-1]
        retreat_vector = above - reference_position - [0., 0., self.cfg.safe_transit_clearance]
        if not getattr(self, 'compact_log', False):
            print('[pregrasp confirmed] selected grasp IK -> object +/-X away from box; '
                  f'retreat_vector={np.array2string(retreat_vector, precision=4)}, '
                  f'extra_face_approach={np.array2string(self.grasp - reference_position, precision=4)}, '
                  f'above_object={np.array2string(above, precision=4)}', flush=True)

    def _check_arm_path(self, qpos, targets, grasp_rotation, endpoints=None, *, final_endpoint=None, rotations=None):
        motion = self.motion
        native = getattr(motion.ik, "native_constraints_only", False)
        self.last_candidate_ik_failure = None
        self.last_candidate_ik_converged = True
        qpos = qpos.copy()
        position_error = rotation_error = 0.0
        minimum_clearance = np.inf
        minimum_outward = np.inf
        arm_solutions = [qpos[motion.ik.qadr].copy()]
        for index, target in enumerate(targets):
            rotation = grasp_rotation if rotations is None else rotations[index]
            try:
                if final_endpoint is not None and index == len(targets) - 1:
                    solution = np.asarray(final_endpoint).copy()
                    motion.ik._validate_interpolation_path(qpos, solution)
                elif endpoints is None:
                    kwargs = {"tolerance_stage": "approach" if index == 0 else "grasp"} if native else {}
                    solution = motion.ik.solve(qpos, target, rotation, "grasp_site", True, **kwargs)
                    if native:
                        self.last_candidate_ik_converged &= getattr(motion.ik, "last_solve_converged", True)
                else:
                    solution = endpoints[index]
                    motion.ik._validate_interpolation_path(qpos, solution)
            except RuntimeError as error:
                self.last_candidate_ik_failure = str(error)
                self.last_candidate_ik_converged = False
                if native:
                    print(f"UpperBodyIK waypoint {index}: {error}", flush=True)
                if self.config.controller.standing.enabled:
                    print(f"standing preflight waypoint {index}: {error}", flush=True)
                return False, np.inf, np.inf, -np.inf, -np.inf, -np.inf, None
            qpos[motion.ik.qadr] = solution
            arm_solutions.append(solution.copy())
            data = motion.ik.data
            data.qpos[:] = qpos
            mujoco.mj_forward(motion.model, data)
            dp, dr = motion.ik._pose_error(
                data,
                target,
                rotation,
                "grasp_site",
                True,
            )
            position_error = max(position_error, float(np.linalg.norm(dp)))
            rotation_error = max(rotation_error, float(np.linalg.norm(dr)))
            if not native:
                minimum_clearance = min(minimum_clearance, motion.ik.elbow_clearance(data))
                minimum_outward = min(minimum_outward, motion.ik.elbow_outward_offset(data))
        if native:
            # solve() enforces bounds and the active convergence policy. The
            # simulator can explicitly allow final iterates that did not converge.
            return (True, position_error, rotation_error, np.nan, np.inf, np.inf,
                    (np.stack(arm_solutions[1:]), {}) if endpoints is None else None)
        reachable = (
            position_error <= self.cfg.pose_selection_ik_position_tolerance
            and rotation_error <= np.deg2rad(self.cfg.pose_selection_ik_orientation_tolerance_deg)
            and minimum_clearance >= motion.settings.ik.min_elbow_clearance - 1e-6
            and minimum_outward >= motion.settings.ik.min_elbow_outward_offset - 1e-6
        )
        if not reachable and self.config.controller.standing.enabled:
            if not getattr(self, 'compact_log', False):
                print(
                    f"standing preflight: position={position_error:.4f} m, "
                    f"rotation={np.degrees(rotation_error):.1f} deg, "
                    f"elbow_clearance={minimum_clearance:.4f} m, outward={minimum_outward:.4f} m",
                    flush=True,
                )
        # Retain this anatomical value for diagnostics only. It is deliberately
        # not a selection constraint because the useful side depends on object
        # yaw and workspace location.
        thumb_y = data.xpos[motion.model.body("right_thumb_1").id, 1]
        finger_y = np.mean(
            [
                data.xpos[motion.model.body(name).id, 1]
                for name in (
                    "right_index_1",
                    "right_middle_1",
                    "right_ring_1",
                    "right_little_1",
                )
            ]
        )
        thumb_outward_margin = float(finger_y - thumb_y)
        thumb_path_clearance, hand_path_clearance, table_clear = self._hand_approach_clearance(
            qpos,
            arm_solutions,
            targets[-1],
        )
        reachable = reachable and table_clear
        return (
            reachable,
            position_error,
            rotation_error,
            thumb_outward_margin,
            thumb_path_clearance,
            hand_path_clearance,
            (np.stack(arm_solutions[1:]), {}) if reachable and endpoints is None else None,
        )

    def _select_curobo_path(self, qpos, targets, rotation):
        motion, cfg = self.motion, self.cfg
        ik = motion.ik
        above_solutions, close_solutions = self.curobo_ik.solve(
            qpos, targets, rotation, return_seeds=cfg.curobo_return_seeds,
        )
        strict = float(cfg.pose_selection_min_hand_object_clearance)
        floor = cfg.pose_selection_fallback_hand_clearance
        floor = strict if floor is None else float(floor)
        ranked = []
        best = (False, np.inf, np.inf, -np.inf, -np.inf, -np.inf, None)
        rejected_kinematics = rejected_hand = rejected_elbow = rejected_descent = 0
        position_limit = cfg.get("curobo_descent_position_limit_m")
        orientation_limit_deg = cfg.get("curobo_descent_orientation_limit_deg")
        orientation_limit = None if orientation_limit_deg is None else np.deg2rad(orientation_limit_deg)
        for above in above_solutions:
            for close in close_solutions:
                endpoints = np.stack((above, close))
                result = self._check_arm_path(qpos, targets, rotation, endpoints)
                if not result[0]:
                    rejected_kinematics += 1
                    continue
                if result[5] < floor:
                    rejected_hand += 1
                    continue
                descent = close - above
                samples = max(
                    int(cfg.pose_selection_path_samples),
                    int(np.ceil(np.max(np.abs(descent)) / ik.settings.interpolation_max_step)),
                )
                min_outward = np.inf
                max_position_error = max_orientation_error = 0.0
                for phase in np.linspace(0.0, 1.0, samples + 1):
                    ik.data.qpos[:] = qpos
                    ik.data.qpos[ik.qadr] = above + phase * descent
                    mujoco.mj_forward(motion.model, ik.data)
                    min_outward = min(min_outward, ik.elbow_outward_offset(ik.data))
                    target = targets[0] + phase * (targets[1] - targets[0])
                    dp, dr = ik._pose_error(ik.data, target, rotation, "grasp_site", True)
                    max_position_error = max(max_position_error, float(np.linalg.norm(dp)))
                    max_orientation_error = max(max_orientation_error, float(np.linalg.norm(dr)))
                if min_outward < ik.settings.min_elbow_outward_offset - 1e-6:
                    rejected_elbow += 1
                    continue
                if (
                    (position_limit is not None and max_position_error > position_limit)
                    or (orientation_limit is not None and max_orientation_error > orientation_limit)
                ):
                    rejected_descent += 1
                    continue
                travel = float(np.linalg.norm(above - qpos[ik.qadr]) + np.linalg.norm(descent))
                wrist_error = (
                    max_position_error / cfg.pose_selection_ik_position_tolerance
                    + max_orientation_error / np.deg2rad(cfg.pose_selection_ik_orientation_tolerance_deg)
                )
                key = (
                    result[5] < strict,
                    wrist_error + travel - min(min_outward, ik.settings.elbow_outward_target)
                    / ik.settings.elbow_outward_target,
                )
                ranked.append((key, result, endpoints, {
                        "min_descent_elbow_outward_m": float(min_outward),
                        "max_descent_position_error_m": max_position_error,
                        "max_descent_orientation_error_deg": float(np.degrees(max_orientation_error)),
                        "joint_travel_rad": travel,
                }))
        # Extend the selected closing configuration upward before committing
        # to it. Re-solving after closure can switch the elbow configuration
        # while the hand is already loaded.
        lift_rejected = 0
        checked_closes = set()
        for _, result, endpoints, metrics in sorted(ranked, key=lambda item: item[0]):
            close_key = tuple(np.round(endpoints[1], 5))
            if close_key in checked_closes:
                continue
            checked_closes.add(close_key)
            lift_qpos = qpos.copy()
            lift_qpos[ik.qadr] = endpoints[1]
            lift_solutions = []
            for height in (cfg.test_lift_height, cfg.lift_height):
                target = targets[1] + np.array([0.0, 0.0, height])
                try:
                    solution = ik.solve(lift_qpos, target, rotation, "grasp_site", True)
                except RuntimeError:
                    lift_rejected += 1
                    break
                lift_qpos[ik.qadr] = solution
                lift_solutions.append(solution)
            if len(lift_solutions) == 2:
                best = (*result[:-1], (np.vstack((endpoints, lift_solutions)), metrics))
                break
        if not getattr(self, 'compact_log', False):
            print(
                f"cuRobo path pairs: above={len(above_solutions)}, close={len(close_solutions)}, "
                f"kinematics_rejected={rejected_kinematics}, hand_clearance_rejected={rejected_hand}, "
                f"descent_elbow_rejected={rejected_elbow}, descent_tracking_rejected={rejected_descent}, "
                f"lift_rejected={lift_rejected}, passed={best[0]}",
                flush=True,
            )
        return best

    def _hand_approach_clearance(self, qpos, arm_solutions, grasp_position):
        """Minimum thumb and whole-hand distance before intended contact."""
        if not getattr(self.cfg, 'geometry_checks_enabled', True):
            return np.inf, np.inf, True
        motion = self.motion
        data = motion.ik.data
        samples = int(self.cfg.pose_selection_path_samples)
        thumb_minimum = np.inf
        hand_minimum = np.inf
        for segment, (start, end) in enumerate(
            zip(arm_solutions[:-1], arm_solutions[1:])
        ):
            for fraction in np.linspace(0.0, 1.0, samples + 1)[1:]:
                data.qpos[:] = qpos
                data.qpos[motion.ik.qadr] = start + fraction * (end - start)
                mujoco.mj_forward(motion.model, data)
                if self.execution_obstacle_clearance is not None and self._arm_near_table(
                    data, self.execution_obstacle_clearance,
                ):
                    if self.config.controller.standing.enabled:
                        distances = [
                            (mujoco.mj_geomDistance(motion.model, data, arm, table, 0.1, None), arm)
                            for arm, table in self.arm_table_pairs
                        ]
                        distance, geom = min(distances)
                        print(
                            f"standing preflight table: segment={segment}, phase={fraction:.2f}, "
                            f"geom={motion.model.geom(geom).name}, clearance={distance:.4f} m",
                            flush=True,
                        )
                    return thumb_minimum, hand_minimum, False
                if segment == 1 and (
                    data.site("grasp_site").xpos[2] - grasp_position[2]
                    < self.cfg.pose_selection_thumb_precontact_height
                ):
                    continue
                for hand_geom in self.hand_collision_geoms:
                    distance = mujoco.mj_geomDistance(
                        motion.model,
                        data,
                        self.object_geom,
                        hand_geom,
                        0.2,
                        None,
                    )
                    hand_minimum = min(hand_minimum, float(distance))
                    if hand_geom in self.thumb_collision_geoms:
                        thumb_minimum = min(thumb_minimum, float(distance))
        return thumb_minimum, hand_minimum, True

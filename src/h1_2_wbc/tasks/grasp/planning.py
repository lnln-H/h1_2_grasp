"""Solve arm endpoints and validate approach and lift paths."""

import mujoco
import numpy as np


class GraspPlanningMixin:
    def _candidate_ik_reachable(
        self,
        grasp_position,
        grasp_rotation,
        approach_thumb_yaw,
        state,
        *,
        use_curobo,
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
        for index in motion.hand:
            qpos[motion.qadr[index]] = float(
                motion.model.jnt_range[motion.jids[index], 0]
            )
        thumb_yaw_index = motion.names.index("right_thumb_1_joint")
        qpos[motion.qadr[thumb_yaw_index]] = float(
            np.clip(
                approach_thumb_yaw,
                *motion.model.jnt_range[motion.jids[thumb_yaw_index]],
            )
        )
        above = np.asarray(grasp_position, dtype=float) + np.array(
            [0.0, 0.0, self.cfg.safe_transit_clearance]
        )
        if use_curobo:
            return self._select_curobo_path(qpos, np.stack((above, grasp_position)), grasp_rotation)
        return self._check_arm_path(qpos, (above, grasp_position), grasp_rotation)

    def _check_arm_path(self, qpos, targets, grasp_rotation, endpoints=None):
        motion = self.motion
        qpos = qpos.copy()
        position_error = rotation_error = 0.0
        minimum_clearance = np.inf
        minimum_outward = np.inf
        arm_solutions = [qpos[motion.ik.qadr].copy()]
        for index, target in enumerate(targets):
            try:
                if endpoints is None:
                    solution = motion.ik.solve(qpos, target, grasp_rotation, "grasp_site", True)
                else:
                    solution = endpoints[index]
                    motion.ik._validate_interpolation_path(qpos, solution)
            except RuntimeError as error:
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
                grasp_rotation,
                "grasp_site",
                True,
            )
            position_error = max(position_error, float(np.linalg.norm(dp)))
            rotation_error = max(rotation_error, float(np.linalg.norm(dr)))
            minimum_clearance = min(minimum_clearance, motion.ik.elbow_clearance(data))
            minimum_outward = min(minimum_outward, motion.ik.elbow_outward_offset(data))
        reachable = (
            position_error <= self.cfg.pose_selection_ik_position_tolerance
            and rotation_error <= np.deg2rad(self.cfg.pose_selection_ik_orientation_tolerance_deg)
            and minimum_clearance >= motion.settings.ik.min_elbow_clearance - 1e-6
            and minimum_outward >= motion.settings.ik.min_elbow_outward_offset - 1e-6
        )
        if not reachable and self.config.controller.standing.enabled:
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

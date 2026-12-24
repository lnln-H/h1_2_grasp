"""Check command clearances and handle the standing arm preparation."""

import mujoco
import numpy as np
from time import perf_counter
from h1_2_wbc.planning.grasp.errors import ObstacleClearanceError
from h1_2_wbc.planning.joint_path import JointPathError, plan_joint_path


class GraspClearanceMixin:
    def _execution_object_pose(self):
        """Use measured/accepted pose, never the private model's default object."""
        state = self.state
        if state.object_pose_trusted and state.object_position is not None:
            position, quaternion = state.object_position, state.object_quaternion
        else:
            position = getattr(self, "planning_object_position", None)
            quaternion = getattr(self, "planning_object_quaternion", None)
        if position is None or quaternion is None:
            return None
        position, quaternion = np.asarray(position, dtype=float), np.asarray(quaternion, dtype=float)
        if (position.shape != (3,) or quaternion.shape != (4,)
                or not np.isfinite(position).all() or not np.isfinite(quaternion).all()
                or np.linalg.norm(quaternion) < 1e-9):
            raise RuntimeError("Invalid measured object pose for clearance checking")
        return position, quaternion / np.linalg.norm(quaternion)

    def _arm_table_collision_pairs(self):
        model = self.motion.model
        roots = {model.body(f"{side}_shoulder_pitch_link").id for side in ("left", "right")}
        bodies = set(roots)
        for i in range(1, model.nbody):
            if model.body_parentid[i] in bodies:
                bodies.add(i)
        table_body = model.body("table").id
        arm_geoms = [
            geom for geom in range(model.ngeom)
            if model.geom_bodyid[geom] in bodies and model.geom_contype[geom]
        ]
        self.arm_collision_geoms = arm_geoms
        return [
            (arm, table)
            for table in range(model.ngeom)
            if model.geom_bodyid[table] == table_body and model.geom_contype[table]
            for arm in arm_geoms
        ]

    def _clearance_context(self):
        """Freeze measured geometry and initial margins for one path search."""
        motion = self.motion
        model, measured, probe = motion.model, motion.data, self.obstacle_probe
        object_margin = getattr(self, "execution_object_clearance", None)
        strict_object = object_margin is not None
        obstacle_margin = self.execution_obstacle_clearance
        margin = object_margin if strict_object else obstacle_margin
        pairs = ([] if obstacle_margin is None else
                 [(arm, table, "table", float(obstacle_margin)) for arm, table in self.arm_table_pairs])
        object_pose = self._execution_object_pose()
        if object_pose is not None and margin is not None:
            pairs.extend((arm, self.object_geom, "object", float(margin)) for arm in self.arm_collision_geoms)
        qpos = measured.qpos.copy()
        if object_pose is not None:
            address = model.joint("object_free").qposadr[0]
            qpos[address:address + 3] = object_pose[0]
            qpos[address + 3:address + 7] = object_pose[1]
        probe.qpos[:] = qpos
        mujoco.mj_kinematics(model, probe)
        limits = [mujoco.mj_geomDistance(model, probe, arm, obstacle, distance, None)
                  for arm, obstacle, _, distance in pairs]
        return qpos, pairs, limits, strict_object

    def _check_execution_clearance(self, action):
        """Validate the actual measured-to-command sweep before publishing."""
        if not getattr(self.cfg, 'geometry_checks_enabled', True):
            return
        motion = self.motion
        start = motion.data.qpos[motion.qadr].copy()
        goal = start.copy()
        goal[motion.robot] = action["joint_position"]
        goal[motion.all_hand] = action["hand_position"]
        if not np.array_equal(start, goal):
            self._check_clearance_segment(start, goal, self._clearance_context())

    def _check_clearance_segment(self, start, goal, context):
        """Use identical clearance/contact rules for RRT edges and live commands."""
        if not getattr(self.cfg, 'geometry_checks_enabled', True):
            return
        motion = self.motion
        model, probe = motion.model, self.obstacle_probe
        qpos, pairs, limits, strict_object = context
        if not pairs:
            return
        probe.qpos[:] = qpos
        addresses = motion.qadr
        intentional_grip = self.stage in (
            "CLOSE", "TEST_LIFT", "REGRASP_LOWER", "REGRASP_OPEN", "LIFT", "HOLD", "DONE",
        )
        separating = self.stage in ("VISION_RETRY_OPEN", "VISION_RETRY_RETREAT")
        options = getattr(self.cfg, 'object_replanning', {})
        resolution = float(options.get('collision_step_rad', .015))
        samples = max(2, int(np.ceil(np.max(np.abs(goal - start)) / resolution)))
        for fraction in np.linspace(0.0, 1.0, samples + 1)[1:]:
            probe.qpos[addresses] = start + fraction * (goal - start)
            mujoco.mj_kinematics(model, probe)
            near_grasp = (
                self.stage == "DESCEND"
                and probe.site("grasp_site").xpos[2] - self.grasp[2]
                <= self.cfg.pose_selection_thumb_precontact_height
            )
            if strict_object and near_grasp:
                near_grasp = np.linalg.norm(probe.site("grasp_site").xpos - self.grasp) <= self.cfg.pose_selection_thumb_precontact_height
            for (arm, obstacle, name, margin), limit in zip(pairs, limits):
                if (not strict_object and name == "object" and arm in self.hand_collision_geoms
                        and (intentional_grip or near_grasp)):
                    continue
                distance = mujoco.mj_geomDistance(model, probe, arm, obstacle, margin, None)
                # Release may start with fingers touching the block. Permit
                # separation, while rejecting deeper or newly created contact.
                floor = limit if name == "object" and separating else max(0.0, limit)
                if strict_object and name == "object":
                    finger = (model.geom(arm).name or "").startswith(
                        ("right_thumb_", "right_index_", "right_middle_", "right_ring_", "right_little_"))
                    if finger and (intentional_grip or near_grasp or separating):
                        # Grasp and retry release finger contact is handled by
                        # physics, without a penetration-depth command stop.
                        continue
                if distance < floor - 1e-5:
                    raise ObstacleClearanceError(
                        f"{self.stage}: arm motion blocked by {name} clearance guard; "
                        f"part={model.geom(arm).name}, clearance={distance * 1000:.2f} mm, "
                        f"required={floor * 1000:.2f} mm"
                    )

    def _prepare_object_route(self, *, force=False):
        """Check the whole approach and replace a blocked segment with a detour.

        Only unloaded approach stages can replan. Loaded lifting/holding keeps
        its existing contact policy rather than swinging a held object around.
        """
        options = self.cfg.get('object_replanning', {})
        motion = self.motion
        if (not getattr(self.cfg, 'geometry_checks_enabled', True)
                or not options.get('enabled', False) or self.execution_object_clearance is None
                or self.finished or motion.arm_goal is None
                or self.stage not in ('VISION_READY', 'SAFE_LIFT', 'ABOVE_OBJECT', 'DESCEND')
                or self._execution_object_pose() is None):
            return False
        position, rotation, site_name, orientation_site = motion.arm_goal
        key = (self.stage, tuple(position), tuple(rotation.ravel()), site_name, orientation_site)
        if not force and getattr(self, '_object_route_checked_key', None) == key:
            return False
        # Reuse a checked IK endpoint when available; the target pose and native
        # IK tolerances are unchanged. Cartesian detours are explicitly joint-space.
        if motion.ik_method in ('cartesian_interpolate', 'foot_cartesian'):
            solution = motion.ik.solve_cartesian(motion.data.qpos, position, rotation,
                                                 site_name, orientation_site)
        elif motion.arm_solution is not None:
            solution = motion.arm_solution.copy()
        elif motion.arm_posture_reference is not None:
            solution = np.asarray(motion.arm_posture_reference).copy()
        else:
            solution = motion.ik.solve(
                motion.data.qpos, position, rotation, site_name, orientation_site,
                tolerance_stage=getattr(motion, 'arm_ik_stage', None))
        motion.ik._validate_interpolation_path(motion.data.qpos, solution)
        indices = motion.ik_joints
        actual = motion.data.qpos[motion.qadr].copy()
        baseline = motion.target.copy()
        goal = baseline.copy()
        goal[indices] = solution
        context = self._clearance_context()
        cause = 'live command sweep blocked; replacing the nominal path'
        try:
            self._check_clearance_segment(actual, goal, context)
            if not force:
                self._object_route_checked_key = key
                return False
        except ObstacleClearanceError as error:
            cause = str(error)
        attempts = getattr(self, '_object_route_attempts', {})
        count = attempts.get(key, 0)
        if count >= int(options.get('max_replans', 3)):
            raise ObstacleClearanceError(f'{self.stage}: object replanning limit reached; {cause}')
        attempts[key] = count + 1
        self._object_route_attempts = attempts
        print(f'[object replan] stage={self.stage}, attempt={count + 1}, cause={cause}', flush=True)

        def full(q):
            command = baseline.copy()
            command[indices] = q
            return command

        def edge_valid(a, b):
            try:
                self._check_clearance_segment(full(a), full(b), context)
                return True
            except ObstacleClearanceError:
                return False

        began = perf_counter()
        event = {'stage': self.stage, 'time_s': float(self.state.time), 'attempt': count + 1,
                 'clearance_m': float(self.execution_object_clearance), 'cause': cause}
        try:
            path = plan_joint_path(
                actual[indices], solution, motion.ik.solver.low, motion.ik.solver.high,
                edge_valid, seed=int(options.get('seed', 0)) + count,
                max_iterations=int(options.get('max_iterations', 600)),
                extension_step=float(options.get('extension_step_rad', .15)),
                time_limit_s=float(options.get('time_limit_s', 2.)))
            # Check the measured-to-first command transition as well, including
            # hand/left-arm goals that are fixed during the arm-only search.
            self._check_clearance_segment(actual, full(path[0]), context)
            for start, end in zip(path[:-1], path[1:]):
                self._check_clearance_segment(full(start), full(end), context)
            motion.set_clearance_route(path)
        except (JointPathError, ObstacleClearanceError) as error:
            event.update(status='no_path', reason=str(error), planning_seconds=perf_counter() - began)
            self.object_replan_events.append(event)
            raise ObstacleClearanceError(f'{self.stage}: object replan failed: {error}') from error
        self._object_route_checked_key = key
        event.update(status='planned', waypoint_count=len(path), planning_seconds=perf_counter() - began,
                     joint_names=[motion.names[i] for i in indices], joint_path_rad=path.tolist())
        self.object_replan_events.append(event)
        if not getattr(self, 'compact_log', False):
            print(f'[object replan] stage={self.stage}, planned {len(path)} waypoints, '
                  f'margin={self.execution_object_clearance * 1000:.2f} mm, '
                  f'elapsed={event["planning_seconds"]:.3f}s', flush=True)
        return True

    def _move_clear_arm_joints(self, positions):
        motion = self.motion
        model = motion.model
        motion.move_arm_joints(positions)
        indices = np.array(list(motion.arm_joint_goal))
        addresses = motion.qadr[indices]
        start = motion.data.qpos[addresses].copy()
        goal = np.array(list(motion.arm_joint_goal.values()))
        probe = mujoco.MjData(model)
        probe.qpos[:] = motion.data.qpos
        for fraction in (np.linspace(0, 1, 33) if getattr(self.cfg, 'geometry_checks_enabled', True) else ()):
            probe.qpos[addresses] = start + fraction * (goal - start)
            mujoco.mj_kinematics(model, probe)
            if self._arm_near_table(probe, 0.025):
                motion.hold_current()
                raise RuntimeError("Arm path has less than 25 mm of table clearance")
        motion.hold_current()
        self.chest_indices = indices
        self.chest_start = start
        self.chest_goal = goal
        self.chest_duration = max(1.0, np.max(np.abs(goal - start)) / 0.25)

    def _arm_near_table(self, data, clearance):
        if not getattr(self.cfg, 'geometry_checks_enabled', True):
            return False
        return any(
            mujoco.mj_geomDistance(self.motion.model, data, arm, table, clearance, None) < clearance
            for arm, table in self.arm_table_pairs
        )

    def _tick_hands_to_chest(self, elapsed):
        motion = self.motion
        indices = self.chest_indices
        fraction = min(1.0, elapsed / self.chest_duration)
        motion.target[indices] = self.chest_start + fraction * (self.chest_goal - self.chest_start)
        error = np.max(np.abs(motion.data.qpos[motion.qadr[indices]] - self.chest_goal))
        speed = np.max(np.abs(motion.data.qvel[motion.model.jnt_dofadr[motion.jids[indices]]]))
        if (fraction == 1.0 and (not self.cfg.get('motion_feedback_checks_enabled', True)
                or (error <= np.deg2rad(self.cfg.joint_tolerance_deg)
                    and speed <= np.deg2rad(self.cfg.speed_tolerance_deg_s)))):
            if self.stage == 'VISION_RETURN_CHEST':
                motion.hold_current()
                self.vision_initial_arm = {
                    motion.names[i]: float(motion.data.qpos[motion.qadr[i]]) for i in motion.arm
                }
                self._finish_vision_localization()
            elif self.stage == "HANDS_LIFT_CLEAR" and self.chest_arm is not None:
                self._move_clear_arm_joints(self.chest_arm)
                self.transition("HANDS_TO_CHEST")
            else:
                motion.hold_current()
                self._begin_grasp(self.state)
        elif elapsed > (self.cfg.vision_return_timeout if self.stage == 'VISION_RETURN_CHEST'
                        else self.cfg.motion_timeout):
            motion.hold_current()
            raise RuntimeError("Configured arm joints did not settle at the chest posture")

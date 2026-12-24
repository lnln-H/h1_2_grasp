"""Grasp task lifecycle, controller dispatch, and result reporting."""

import mujoco
import numpy as np
from h1_2_wbc.tasks.base import TaskController
from h1_2_wbc.planning.grasp.errors import ObstacleClearanceError
from .vision import VisionGraspMixin
from h1_2_wbc.planning.grasp.context import GraspCandidateContext
from .planning import GraspPlanningMixin
from .clearance import GraspClearanceMixin
from .execution import GraspExecutionMixin


class GraspTask(
    VisionGraspMixin,
    GraspCandidateContext,
    GraspPlanningMixin,
    GraspClearanceMixin,
    GraspExecutionMixin,
    TaskController,
):
    def __init__(self, model, metadata, config):
        GraspCandidateContext.__init__(self, model, metadata, config)
        self.verification_mode = str(self.cfg.get("verification_mode", "contact_and_lift"))
        if self.verification_mode not in ("contact_and_lift", "attempt_only"):
            raise ValueError("task.verification_mode must be contact_and_lift or attempt_only")
        self.verification_status = "pending"
        if self.cfg.get("curobo_elbow_path", False):
            if config.controller.standing.enabled or self.motion.ik_method != "solve_then_interpolate":
                raise ValueError("cuRobo elbow path execution requires a fixed base and solve_then_interpolate IK")
            from h1_2_wbc.kinematics.curobo_ik import CuroboGraspIK, CuroboWorker

            worker_python = self.cfg.curobo_python
            self.curobo_ik = (
                CuroboWorker(worker_python, metadata["scene_path"], self.motion.ik, self.cfg)
                if worker_python else CuroboGraspIK(self.motion.ik, self.cfg)
            )
        self.chest_arm = self.cfg.get("chest_arm")
        self.chest_clearance_arm = self.cfg.get("chest_clearance_arm")
        self.execution_obstacle_clearance = self.cfg.get("execution_obstacle_clearance")
        self.execution_object_clearance = self.cfg.get("execution_object_clearance")
        replan = self.cfg.get('object_replanning', {})
        if replan.get('enabled', False):
            if self.execution_object_clearance is None or not getattr(self.motion.ik, 'native_constraints_only', False):
                raise ValueError('Object replanning requires object clearance and UpperBodyIK')
            values = [replan['max_iterations'], replan['max_replans'], replan['extension_step_rad'],
                      replan['collision_step_rad'], replan['time_limit_s']]
            if not np.isfinite(values).all() or min(values) <= 0:
                raise ValueError('Object replanning budgets and step sizes must be positive')
        if self.execution_object_clearance is not None:
            if not np.isfinite(self.execution_object_clearance) or self.execution_object_clearance <= 0:
                raise ValueError("task.execution_object_clearance must be finite and positive")
            self.obstacle_probe = mujoco.MjData(model)
        if self.execution_obstacle_clearance is not None:
            if not np.isfinite(self.execution_obstacle_clearance) or self.execution_obstacle_clearance <= 0:
                raise ValueError("task.execution_obstacle_clearance must be finite and positive")
            self.obstacle_probe = mujoco.MjData(model)
        if (self.chest_arm is not None or self.cfg.get('vision_return_arm') is not None
                or self.execution_obstacle_clearance is not None
                or self.execution_object_clearance is not None):
            self.arm_table_pairs = self._arm_table_collision_pairs()
        self.object_geom = model.geom("object_geom").id
        self.thumb_collision_geoms = tuple(
            geom_id
            for geom_id in range(model.ngeom)
            if (model.geom(geom_id).name or "").startswith(self.motion.side + "_thumb_")
            and "_collision_" in model.geom(geom_id).name
        )
        if not self.thumb_collision_geoms:
            raise ValueError("Active thumb collision geometry is required for grasp-path checks")
        hand_root = model.body(self.motion.side + "_base_link").id

        def belongs_to_hand(geom_id):
            body_id = int(model.geom_bodyid[geom_id])
            while body_id > 0:
                if body_id == hand_root:
                    return True
                body_id = int(model.body_parentid[body_id])
            return False

        self.hand_collision_geoms = tuple(
            geom_id
            for geom_id in range(model.ngeom)
            if "_collision_" in (model.geom(geom_id).name or "")
            and belongs_to_hand(geom_id)
        )
        if not self.hand_collision_geoms:
            raise ValueError("Right-hand collision geometry is required for grasp-path checks")

    def reuse_resources_from(self, previous):
        """Keep the CUDA worker warm across resets of the same scene."""
        worker = self.curobo_ik
        old_worker = getattr(previous, "curobo_ik", None)
        if (
            worker is not None
            and type(old_worker) is type(worker)
            and getattr(worker, "setup", None) is not None
            and worker.setup == old_worker.setup
            and worker.python == old_worker.python
            and old_worker.process is not None
            and old_worker.process.poll() is None
        ):
            self.curobo_ik = old_worker
            previous.curobo_ik = None



    def reset(self, state):
        self.motion.update(state)
        motion = self.motion
        self.observation_reference_rotation = None
        self.state = state
        # Persist the exact post-reset state so paired controller runs can prove
        # that they started from identical robot, hand, and object poses.
        self.initial_robot_joint_names = tuple(state.robot_joint_names)
        self.initial_robot_joint_position = state.joint_position.copy()
        self.initial_hand_joint_names = tuple(state.hand_joint_names)
        self.initial_hand_joint_position = state.hand_position.copy()
        self.initial_object_position = None if state.object_position is None else state.object_position.copy()
        self.initial_object_quaternion = None if state.object_quaternion is None else state.object_quaternion.copy()
        self.initial_object_z = None if state.object_position is None else float(state.object_position[2])
        self.planning_camera_position = None
        self.verification_status = "pending"
        self.stage = "OBSERVE"
        self.start = state.time
        self.position = None
        self.finished = False
        self.success = False
        self.reason = ""
        self.hold_time = 0.0
        self.contact_frames = 0
        self.test_lift_frames = 0
        self.test_lift_retries = 0
        self.vision_retry_events = []
        self.failed_grasp_rotation = None
        self.reset_pose_tracker_requested = False
        self.observation_hand_shape_events = []
        self.grasp_candidate_diagnostics = []
        self.grasp_ik_backend = None
        self.grasp_hand_yaw_offset_deg = None
        self.curobo_fallback_events = []
        self.saved_arm_plan = None
        self.curobo_paths_executed = []
        self.test_lift_diagnostics = []
        self.object_replan_events = []
        self._object_route_checked_key = None
        self._object_route_attempts = {}
        self._above_object_last_log_elapsed = float('-inf')
        self.test_lift_start_position = None
        self.test_lift_start_object_z = None
        self.active_test_lift_diagnostic = None
        self.grip_preload = float(self.cfg.grip_preload_rad)
        self.last_grip_recovery = state.time
        self.events = []
        self.minimum_elbow_outward_offset = motion.elbow_outward_offset(motion.data)
        # Optional calibrated eye-in-hand localization. Only the target used by
        # the saved-pose geometry is replaced; every control segment below is
        # identical whether the pose came from the simulator or from RGB-D.
        self.vision_localization = bool(self.cfg.get("initialize_at_target_source", "sim") == "vision")
        self.localization_source = "vision" if self.vision_localization else "sim"
        self.planning_observation_source = None
        self.planning_object_position = None
        self.planning_object_quaternion = None
        self.localization_applied = False
        self.pose_path = None
        self.saved_pose = None
        self.saved_pose_candidates = self._load_pose_candidates() if self.cfg.use_saved_pose else []
        if self.config.controller.standing.enabled:
            motion.hold_current()
            self.transition("STAND_SETTLE")
            return
        self._start_arm_preparation(state)

    def _start_arm_preparation(self, state):
        motion = self.motion
        if self.chest_arm is not None or self.chest_clearance_arm is not None:
            motion.set_grasp_hand(0)
            try:
                self._move_clear_arm_joints(self.chest_clearance_arm or self.chest_arm)
            except RuntimeError as error:
                motion.hold_current()
                self.fail(str(error))
                return
            self.transition("HANDS_LIFT_CLEAR" if self.chest_clearance_arm else "HANDS_TO_CHEST")
            return
        self._begin_grasp(state)

    def _begin_grasp(self, state):
        motion = self.motion
        if not self.saved_pose_candidates:
            motion.set_grasp_hand(0)
            motion.move(np.array(self.cfg.observe))
            self.transition("OBSERVE")
        else:
            if self.vision_localization:
                self.vision_initial_arm = {
                    motion.names[i]: float(motion.data.qpos[motion.qadr[i]]) for i in motion.arm
                }
                motion.set_grasp_hand(0)
                self._configure_vision_observation_pose()
                if self.cfg.get("vision_observation_arm") is not None:
                    motion.move_arm_joints(self.cfg.vision_observation_arm)
                else:
                    motion.move(
                        self.vision_observe_position,
                        rotation=self.vision_observe_rotation,
                        orientation_site=True,
                    )
                self.transition("VISION_OBSERVE")
                if not getattr(self, 'compact_log', False):
                    print("saved-pose grasp: moving to recorded observation joint waypoint"
                          if self.cfg.get("vision_observation_arm") is not None else
                          "saved-pose grasp: moving wrist camera to observation waypoint", flush=True)
                return
            self.planning_object_position = state.object_position.copy()
            self.planning_object_quaternion = state.object_quaternion.copy()
            self._select_saved_pose(state)
            self._configure_saved_geometry()
            motion.hold_current()
            motion.set_hand_targets(self.approach_fingers)
            self.transition("INITIAL")
            if not getattr(self, 'compact_log', False):
                print(
                    "saved-pose grasp: "
                    f"file={self.pose_path}, object symmetry={self.symmetry_axis.upper()} {self.symmetry_angle:g} deg, "
                    f"safe_lift={np.array2string(self.safe_lift, precision=4)}, "
                    f"above_object={np.array2string(self.above_object, precision=4)}, "
                    f"grasp={np.array2string(self.grasp, precision=4)}",
                    flush=True,
                )

    def transition(self, stage):
        diagnostic = getattr(self, "active_test_lift_diagnostic", None)
        if (getattr(self, "stage", None) == "TEST_LIFT" and stage != "TEST_LIFT"
                and diagnostic is not None and diagnostic["status"] == "running"):
            self._update_test_lift_diagnostics()
            self._report_test_lift("aborted")
        self.stage, self.start = stage, self.state.time
        if stage == 'ABOVE_OBJECT':
            self.pregrasp_dwell_started = None
        if stage == 'DESCEND':
            self.grasp_dwell_started = None
        if stage == "VISION_OBSERVE":
            self._set_observation_hand_shape(0)
        self.events.append({"time": round(self.start, 3), "stage": stage})
        if self.config.controller.standing.enabled:
            data = self.motion.data
            self.events[-1].update(
                pelvis_position_m=data.body("pelvis").xpos.tolist(),
                wrist_position_m=data.site("grasp_site").xpos.tolist(),
            )
        if not getattr(self, 'compact_log', False):
            print(f"[{self.start:5.2f}s] grasp: {stage}", flush=True)

    def tick(self, state):
        self.state = state
        w = self.motion
        w.update(state)
        self.minimum_elbow_outward_offset = min(
            self.minimum_elbow_outward_offset,
            w.elbow_outward_offset(w.data),
        )
        elapsed = state.time - self.start
        cfg = self.cfg
        if (self.verification_mode == "contact_and_lift"
                and self.stage in ("TEST_LIFT", "LIFT", "HOLD", "DONE")
                and state.object_position is None):
            self.fail("Measured object pose is unavailable for grip verification")
            return
        try:
            if self.stage in ('FINISH_OPEN', 'FINISH_OBSERVE', 'FINISH_LOWER'):
                self._tick_finish(elapsed)
                return
            if self.stage == 'FINISH_DONE':
                return
            if self.stage == "STAND_SETTLE":
                if elapsed >= self.cfg.get("standing_settle_seconds", 2.0):
                    root = w.model.joint("floating_base_joint").dofadr[0]
                    if np.linalg.norm(w.data.qvel[root:root + 3]) < 0.05:
                        self._start_arm_preparation(state)
                    elif elapsed > cfg.motion_timeout:
                        self.fail("Floating base did not settle before arm preparation")
                return
            chest_transit = self.stage in ("HANDS_LIFT_CLEAR", "HANDS_TO_CHEST", "VISION_RETURN_CHEST")
            if self.chest_arm is not None and (chest_transit or self.stage in ("VISION_OBSERVE", "RETURN_INITIAL")):
                if self._arm_near_table(w.data, 0.015):
                    w.hold_current()
                    raise RuntimeError("Arm came within 15 mm of the table before grasping")
            if chest_transit:
                self._tick_hands_to_chest(elapsed)
                return
            if self.stage == "VISION_OBSERVE":
                self._tick_localizing(elapsed)
                return
            if self.stage == "VISION_READY":
                self._tick_vision_ready(elapsed)
                return
            if self.saved_pose_candidates:
                self._tick_saved(elapsed)
                return
            if self.stage == "OBSERVE":
                if elapsed > cfg.observe_delay:
                    if state.object_observation:
                        self.position = state.object_observation["position"].copy()
                        w.move(self.position + [0, 0, cfg.pregrasp_height])
                        self.transition("PREGRASP")
                    elif elapsed > cfg.observe_timeout:
                        self.fail("Wrist camera cannot detect the red block")
            elif self.stage == "PREGRASP" and elapsed > cfg.pregrasp_seconds:
                if state.object_observation:
                    self.position = state.object_observation["position"].copy()
                w.move(self.position + [0, 0, cfg.approach_offset])
                self.transition("APPROACH")
            elif self.stage == "APPROACH" and elapsed > cfg.approach_seconds:
                w.close_from_current(cfg.close_delta)
                self.transition("CLOSE")
            elif self.stage == "CLOSE" and elapsed > cfg.close_seconds:
                if not state.opposing_contacts:
                    self.fail("No opposing thumb/finger contacts after closing")
                else:
                    w.move(self.position + [0, 0, cfg.test_lift_height])
                    self.transition("TEST_LIFT")
            elif self.stage == "TEST_LIFT" and elapsed > cfg.test_lift_seconds:
                # Ground truth is evaluator-only, never fed into grasp planning.
                if state.object_position[2] < self.initial_object_z + cfg.min_test_lift:
                    self.fail("Object did not follow during test lift")
                else:
                    w.move(self.position + [0, 0, cfg.lift_height])
                    self.transition("LIFT")
            elif self.stage == "LIFT" and elapsed > cfg.lift_seconds:
                self.transition("HOLD")
            elif self.stage == "HOLD":
                if state.object_position[2] > self.initial_object_z + cfg.min_lift and state.opposing_contacts:
                    self.hold_time += 1.0 / self.config.simulation.control_hz
                else:
                    self.hold_time = 0
                if self.hold_time >= cfg.hold_seconds:
                    self.success = True
                    self.verification_status = "verified"
                    w.move(self.position + [0, 0, cfg.lower_offset])
                    self.transition("LOWER")
                elif elapsed > cfg.hold_timeout:
                    self.fail("Could not sustain the configured lift and opposing contacts")
            elif self.stage == "LOWER" and elapsed > cfg.lower_seconds:
                w.set_grasp_hand(0)
                self.transition("RELEASE")
            elif self.stage == "RELEASE" and elapsed > cfg.release_seconds:
                w.move(self.position + [0, 0, cfg.retreat_height])
                self.transition("DONE")
                self.finished = True
        except RuntimeError as e:
            self.fail(str(e))

    def act(self, state):
        """Read one observation and return joint position targets."""
        self.tick(state)
        if self.cfg.get("hold_left_arm_at_initial", False):
            for name, position in self.config.controller.initial_arm.items():
                if name.startswith("left_"):
                    self.motion.target[self.motion.names.index(name)] = float(position)
        try:
            self._prepare_object_route()
            action = self.motion.action()
            if (self.execution_obstacle_clearance is not None or self.execution_object_clearance is not None) and (not self.finished or self.success):
                try:
                    self._check_execution_clearance(action)
                except ObstacleClearanceError:
                    if not self._prepare_object_route(force=True):
                        raise
                    action = self.motion.action()
                    self._check_execution_clearance(action)
            return action
        except ObstacleClearanceError as error:
            if self.cfg.get("prefer_opposite_grasp_on_retry", False) and self.stage in (
                "SAFE_LIFT", "ABOVE_OBJECT", "DESCEND", "CLOSE",
            ):
                self._restart_vision_grasp(str(error))
                if not self.finished:
                    release_action = self.motion.action()
                    try:
                        self._check_execution_clearance(release_action)
                        return release_action
                    except ObstacleClearanceError as release_error:
                        self.fail(str(release_error))
            else:
                self.fail(str(error))
            self.motion.hold_current()
            return self.motion.action()
        except RuntimeError as error:
            # A single unreachable one-shot goal fails this trial, rather than
            # aborting a multi-episode comparison run.
            self.fail(str(error))
            self.motion.hold_current()
            return self.motion.action()

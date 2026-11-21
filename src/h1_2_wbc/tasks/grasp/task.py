"""Grasp task lifecycle, controller dispatch, and result reporting."""

import mujoco
import numpy as np
from types import SimpleNamespace
from scipy.spatial.transform import Rotation
from h1_2_wbc.poses import quaternion_multiply, yaw_quaternion
from h1_2_wbc.tasks.grasp_sampling import sample_xy
from h1_2_wbc.tasks.motion import TaskMotion
from .errors import ObstacleClearanceError
from .vision import VisionGraspMixin
from .templates import GraspTemplateMixin
from .selection import GraspSelectionMixin
from .planning import GraspPlanningMixin
from .clearance import GraspClearanceMixin
from .execution import GraspExecutionMixin


class GraspTask(
    VisionGraspMixin,
    GraspTemplateMixin,
    GraspSelectionMixin,
    GraspPlanningMixin,
    GraspClearanceMixin,
    GraspExecutionMixin,
):
    def __init__(self, model, metadata, config):
        self.motion = TaskMotion(model, metadata, config)
        self.config = config
        self.cfg = config.task
        self.outward_hand_yaw_deg = float(self.cfg.get("outward_hand_yaw_deg", 0.0))
        if not 0.0 <= self.outward_hand_yaw_deg <= 90.0:
            raise ValueError("task.outward_hand_yaw_deg must be between 0 and 90")
        self.outward_hand_yaw_rotations = (
            Rotation.from_euler(
                "z", [[-self.outward_hand_yaw_deg], [self.outward_hand_yaw_deg]], degrees=True,
            ).as_matrix()
            if self.outward_hand_yaw_deg else None
        )
        self.thumb_vectors = {}
        self.curobo_ik = None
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
        if self.execution_obstacle_clearance is not None:
            if not np.isfinite(self.execution_obstacle_clearance) or self.execution_obstacle_clearance <= 0:
                raise ValueError("task.execution_obstacle_clearance must be finite and positive")
            self.obstacle_probe = mujoco.MjData(model)
        if self.chest_arm is not None or self.execution_obstacle_clearance is not None:
            self.arm_table_pairs = self._arm_table_collision_pairs()
        self.object_geom = model.geom("object_geom").id
        self.thumb_collision_geoms = tuple(
            geom_id
            for geom_id in range(model.ngeom)
            if (model.geom(geom_id).name or "").startswith("right_thumb_")
            and "_collision_" in model.geom(geom_id).name
        )
        if not self.thumb_collision_geoms:
            raise ValueError("Right-thumb collision geometry is required for grasp-path checks")
        hand_root = model.body("right_base_link").id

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

    def close(self):
        close_solver = getattr(self.curobo_ik, "close", None)
        if close_solver is not None:
            close_solver()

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

    def reset_options(self, rng):
        """Sample the object pose used by both stages of the environment reset."""
        if not self.cfg.randomize_object:
            return {}
        try:
            joint = self.motion.model.joint("object_free")
        except KeyError as error:
            raise ValueError("Object randomization requires an object_free joint") from error
        address = self.motion.model.jnt_qposadr[joint.id]
        low, high = (float(v) for v in self.cfg.object_yaw_range)
        if not np.isfinite([low, high]).all() or low > high:
            raise ValueError("task.object_yaw_range must be two finite ascending radians")
        attempts = int(self.cfg.get("object_sample_max_attempts", 50))
        if attempts <= 0:
            raise ValueError("task.object_sample_max_attempts must be positive")
        for attempt in range(1, attempts + 1):
            position = self.motion.model.qpos0[address : address + 3].copy()
            quaternion = self.motion.model.qpos0[address + 3 : address + 7].copy()
            position[:2] = sample_xy(self.cfg.object_xy_region, rng)
            if self.cfg.randomize_object_yaw:
                # Yaw is applied to the model's initial orientation, so the reset
                # keeps the object upright whatever its rest pose is.
                quaternion = quaternion_multiply(
                    quaternion,
                    yaw_quaternion(rng.uniform(low, high)),
                )
            if self._randomized_pose_has_safe_grasp(position, quaternion):
                break
        else:
            raise RuntimeError(
                f"Could not sample an executable grasp in {attempts} attempts"
            )
        self.object_sample_attempts = attempt
        print(
            f"random object position: {np.array2string(position, precision=4)}, "
            f"yaw: {np.degrees(2 * np.arctan2(quaternion[3], quaternion[0])):.1f} deg, "
            f"sample_attempt={attempt}",
            flush=True,
        )
        return {"object_position": position, "object_quaternion": quaternion}

    def _randomized_pose_has_safe_grasp(self, position, quaternion):
        """Reject random placements for which no configured grasp is executable."""
        if (
            not self.cfg.use_saved_pose
            or self.cfg.get("initialize_at_target_source", "sim") == "vision"
        ):
            return True
        motion = self.motion
        qpos = motion.model.qpos0.copy()
        start_arm = motion.settings.initial_arm if self.chest_arm is None else self.chest_arm
        for name, value in start_arm.items():
            joint = motion.model.joint(name)
            qpos[motion.model.jnt_qposadr[joint.id]] = float(value)
        joint = motion.model.joint("object_free")
        address = motion.model.jnt_qposadr[joint.id]
        qpos[address : address + 3] = position
        qpos[address + 3 : address + 7] = quaternion
        motion.data.qpos[:] = qpos
        mujoco.mj_forward(motion.model, motion.data)
        self.saved_pose_candidates = self._load_pose_candidates()
        try:
            self._select_saved_pose(
                SimpleNamespace(
                    object_position=np.asarray(position, dtype=float),
                    object_quaternion=np.asarray(quaternion, dtype=float),
                ),
                verbose=False,
            )
        except RuntimeError:
            return False
        return True

    def initial_joint_positions(self, state):
        return self.motion.reset(state)

    def set_hand(self, closure):
        self.motion.set_hand(closure)

    def reset(self, state):
        self.motion.update(state)
        motion = self.motion
        self.state = state
        # Persist the exact post-reset state so paired controller runs can prove
        # that they started from identical robot, hand, and object poses.
        self.initial_robot_joint_names = tuple(state.robot_joint_names)
        self.initial_robot_joint_position = state.joint_position.copy()
        self.initial_hand_joint_names = tuple(state.hand_joint_names)
        self.initial_hand_joint_position = state.hand_position.copy()
        self.initial_object_position = state.object_position.copy()
        self.initial_object_quaternion = state.object_quaternion.copy()
        self.initial_object_z = float(state.object_position[2])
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
                motion.move(
                    self.vision_observe_position,
                    rotation=self.vision_observe_rotation,
                    orientation_site=True,
                )
                self.transition("VISION_OBSERVE")
                print("saved-pose grasp: moving wrist camera to observation waypoint", flush=True)
                return
            self.planning_object_position = state.object_position.copy()
            self.planning_object_quaternion = state.object_quaternion.copy()
            self._select_saved_pose(state)
            self._configure_saved_geometry()
            motion.hold_current()
            motion.set_hand_targets(self.approach_fingers)
            self.transition("INITIAL")
            print(
                "saved-pose grasp: "
                f"file={self.pose_path}, object Z symmetry={self.symmetry_angle:g} deg, "
                f"safe_lift={np.array2string(self.safe_lift, precision=4)}, "
                f"above_object={np.array2string(self.above_object, precision=4)}, "
                f"grasp={np.array2string(self.grasp, precision=4)}",
                flush=True,
            )

    def transition(self, stage):
        self.stage, self.start = stage, self.state.time
        if stage == "VISION_OBSERVE":
            self._set_observation_hand_shape(0)
        self.events.append({"time": round(self.start, 3), "stage": stage})
        if self.config.controller.standing.enabled:
            data = self.motion.data
            self.events[-1].update(
                pelvis_position_m=data.body("pelvis").xpos.tolist(),
                wrist_position_m=data.site("grasp_site").xpos.tolist(),
            )
        print(f"[{self.start:5.2f}s] grasp: {stage}", flush=True)

    def fail(self, reason):
        self.finished = True
        self.success = False
        self.reason = reason
        self.transition("FAILED")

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
        try:
            if self.stage == "STAND_SETTLE":
                if elapsed >= self.cfg.get("standing_settle_seconds", 2.0):
                    root = w.model.joint("floating_base_joint").dofadr[0]
                    if np.linalg.norm(w.data.qvel[root:root + 3]) < 0.05:
                        self._start_arm_preparation(state)
                    elif elapsed > cfg.motion_timeout:
                        self.fail("Floating base did not settle before arm preparation")
                return
            chest_transit = self.stage in ("HANDS_LIFT_CLEAR", "HANDS_TO_CHEST")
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
            action = self.motion.action()
            if self.execution_obstacle_clearance is not None and (not self.finished or self.success):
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

    def result_details(self, state):
        """Report grasp-specific metrics without coupling the runner to this task."""
        arm_goal = self.motion.arm_goal
        if arm_goal is None:
            final_position_error = final_orientation_error = None
        else:
            goal_position, goal_rotation, site_name, orientation_site = arm_goal
            site = self.motion.data.site(site_name)
            final_position_error = float(np.linalg.norm(site.xpos - goal_position))
            current_rotation = (
                site.xmat.reshape(3, 3)
                if orientation_site
                else self.motion.data.xmat[self.motion.ik.hand_body].reshape(3, 3)
            )
            final_orientation_error = float(
                np.degrees(Rotation.from_matrix(goal_rotation @ current_rotation.T).magnitude())
            )
        measured_arm = self.motion.data.qpos[self.motion.qadr[self.motion.arm]]
        arm_dofs = self.motion.model.jnt_dofadr[self.motion.jids[self.motion.arm]]
        return {
            "localization_source": self.localization_source,
            "planning_observation_source": self.planning_observation_source,
            "observation_hand_shape_events": self.observation_hand_shape_events,
            "curobo_paths_executed": self.curobo_paths_executed,
            "grasp_ik_backend": self.grasp_ik_backend,
            "grasp_hand_yaw_offset_deg": self.grasp_hand_yaw_offset_deg,
            "curobo_fallback_events": self.curobo_fallback_events,
            "vision_retry_events": self.vision_retry_events,
            "grasp_candidate_diagnostics": self.grasp_candidate_diagnostics,
            "test_lift_diagnostics": self.test_lift_diagnostics,
            "planning_object_position": (
                None if self.planning_object_position is None else self.planning_object_position.tolist()
            ),
            "planning_object_quaternion": (
                None if self.planning_object_quaternion is None else self.planning_object_quaternion.tolist()
            ),
            "object_sample_attempts": int(getattr(self, "object_sample_attempts", 1)),
            "initial_robot_joint_position": dict(
                zip(self.initial_robot_joint_names, self.initial_robot_joint_position.tolist())
            ),
            "initial_hand_joint_position": dict(
                zip(self.initial_hand_joint_names, self.initial_hand_joint_position.tolist())
            ),
            "initial_object_position": self.initial_object_position.tolist(),
            "initial_object_quaternion": self.initial_object_quaternion.tolist(),
            "object_position": state.object_position.tolist(),
            "lift_height_m": float(state.object_position[2] - self.initial_object_z),
            "test_lift_retries": int(self.test_lift_retries),
            "final_elbow_clearance_m": float(self.motion.elbow_clearance(self.motion.data)),
            "final_elbow_outward_offset_m": float(
                self.motion.elbow_outward_offset(self.motion.data)
            ),
            "minimum_elbow_outward_offset_m": float(self.minimum_elbow_outward_offset),
            "final_right_shoulder_roll_rad": float(
                self.motion.data.qpos[
                    self.motion.qadr[self.motion.names.index("right_shoulder_roll_joint")]
                ]
            ),
            "final_goal_position_error_m": final_position_error,
            "final_goal_orientation_error_deg": final_orientation_error,
            "final_arm_joint_error_rad": float(
                np.max(np.abs(measured_arm - self.motion.target[self.motion.arm]))
            ),
            "final_arm_speed_rad_s": float(
                np.max(np.abs(self.motion.data.qvel[arm_dofs]))
            ),
            "grasp_pose": str(self.pose_path) if self.pose_path else None,
            "object_z_symmetry_degrees": self.symmetry_angle if self.localization_applied else None,
            "grasp_pose_selection_score": self.pose_selection_score if self.localization_applied else None,
            "grasp_pose_selection_reachability_score": self.pose_selection_reachability_score if self.localization_applied else None,
            "grasp_pose_rotation_error_degrees": self.pose_rotation_error_deg if self.localization_applied else None,
            "grasp_pose_travel_m": self.pose_travel_m if self.localization_applied else None,
            "grasp_pose_ik_reachable": self.pose_ik_reachable if self.localization_applied else None,
            "grasp_pose_ik_position_error_m": self.pose_ik_position_error_m if self.localization_applied else None,
            "grasp_pose_ik_rotation_error_degrees": self.pose_ik_rotation_error_deg if self.localization_applied else None,
            "grasp_pose_thumb_outward_margin_m": self.pose_thumb_outward_margin_m if self.localization_applied else None,
            "grasp_pose_thumb_path_clearance_m": self.pose_thumb_path_clearance_m if self.localization_applied else None,
            "grasp_pose_hand_path_clearance_m": self.pose_hand_path_clearance_m if self.localization_applied else None,
            "grasp_pose_approach_thumb_yaw_rad": self.pose_approach_thumb_yaw if self.localization_applied else None,
        }

"""Simulation adapter: episode sampling and ground-truth result evaluation."""

from types import SimpleNamespace
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from h1_2_wbc.poses import quaternion_multiply, yaw_quaternion
from h1_2_wbc.simulation.tasks.grasp_sampling import sample_object_position
from h1_2_wbc.tasks.grasp import GraspTask as SharedGraspTask


class GraspTask(SharedGraspTask):
    """All action stages are inherited; only simulator lifecycle stays here."""

    def __init__(self, model, metadata, config):
        super().__init__(model, metadata, config)
        self.execute_unconverged_ik = bool(self.cfg.get("execute_unconverged_ik", False))
        if self.execute_unconverged_ik:
            if (not getattr(self.motion.ik, "native_constraints_only", False)
                    or self.motion.ik_method != "solve_then_interpolate"):
                raise ValueError("Simulation unconverged execution requires one-shot UpperBodyIK")
            self.motion.ik.execute_unconverged = True

    def _motion_ready(self, target, position_tolerance=None, orientation_tolerance_deg=None, *, rotation=None):
        if (not getattr(self, "execute_unconverged_ik", False)
                or self.stage not in ("SAFE_LIFT", "ABOVE_OBJECT", "DESCEND", "TEST_LIFT", "LIFT",
                                      "REGRASP_LOWER")):
            return super()._motion_ready(target, position_tolerance, orientation_tolerance_deg,
                                         rotation=rotation)
        # Wait for the final approximate joint endpoint, rather than a Cartesian
        # tolerance which an unconverged endpoint cannot meet.
        motion = self.motion
        endpoint = motion.arm_solution
        if endpoint is None:
            return False
        measured = motion.data.qpos[motion.qadr[motion.ik_joints]]
        speed = motion.data.qvel[motion.model.jnt_dofadr[motion.jids[motion.ik_joints]]]
        return bool(np.all(np.isfinite(measured)) and np.all(np.isfinite(speed))
                    and np.max(np.abs(measured - endpoint)) <= np.deg2rad(self.cfg.joint_tolerance_deg)
                    and np.max(np.abs(speed)) <= np.deg2rad(self.cfg.speed_tolerance_deg_s))

    def reset_options(self, rng):
        """Sample the object pose used by both stages of the environment reset."""
        if not self.cfg.randomize_object:
            return {}
        try:
            joint = self.motion.model.joint("object_free")
        except KeyError as error:
            raise ValueError("Object randomization requires an object_free joint") from error
        address = self.motion.model.jnt_qposadr[joint.id]
        # Always use the reset model frame, not private data left by the previous episode.
        reference = None
        if self.cfg.object_xy_region.get("frame", "world") == "pelvis":
            reference = mujoco.MjData(self.motion.model)
            mujoco.mj_forward(self.motion.model, reference)
        low, high = (float(v) for v in self.cfg.object_yaw_range)
        if not np.isfinite([low, high]).all() or low > high:
            raise ValueError("task.object_yaw_range must be two finite ascending radians")
        attempts = int(self.cfg.get("object_sample_max_attempts", 50))
        if attempts <= 0:
            raise ValueError("task.object_sample_max_attempts must be positive")
        for attempt in range(1, attempts + 1):
            position = self.motion.model.qpos0[address : address + 3].copy()
            quaternion = self.motion.model.qpos0[address + 3 : address + 7].copy()
            position = sample_object_position(
                self.cfg.object_xy_region, rng, position[2],
                None if reference is None else reference.body("pelvis").xpos,
                None if reference is None else reference.body("pelvis").xmat.reshape(3, 3),
            )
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
        if reference is not None:
            pelvis = reference.body("pelvis")
            local = pelvis.xmat.reshape(3, 3).T @ (position - pelvis.xpos)
            print(f"sampled object pelvis XY (m): {np.array2string(local[:2], precision=4)}, "
                  f"world center Z: {position[2]:.4f} m", flush=True)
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
            "object_replan_events": list(self.object_replan_events),
            "verification_mode": self.verification_mode,
            "verification_status": self.verification_status,
            "motion_ik_backend": type(self.motion.ik).__name__,
            "ik_joint_names": [self.motion.names[i] for i in self.motion.ik_joints],
            "ik_allow_waist": bool(getattr(self.motion.ik, "allow_waist", False)),
            "waist_angle_rad": float(self.motion.data.qpos[self.motion.model.joint("torso_joint").qposadr[0]]),
            "execute_unconverged_ik": self.execute_unconverged_ik,
            "upper_body_ik_solve_calls": getattr(self.motion.ik, "solve_calls", None),
            "upper_body_ik_solve_history": list(getattr(self.motion.ik, "solve_history", [])),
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
            "object_z_symmetry_degrees": (self.symmetry_angle if self.localization_applied
                                          and self.symmetry_axis == 'z' else None),
            "object_grasp_symmetry_axis": self.symmetry_axis if self.localization_applied else None,
            "object_grasp_symmetry_degrees": self.symmetry_angle if self.localization_applied else None,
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

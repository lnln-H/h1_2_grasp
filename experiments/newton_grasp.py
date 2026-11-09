"""H1-2 grasp experiment: edit the observation, approach and grasp logic here."""

import hydra
import mujoco
import numpy as np
from dataclasses import replace
from types import SimpleNamespace
from scipy.spatial.transform import Rotation
from pathlib import Path

from h1_2_wbc.apps.workbench import run_experiment
from h1_2_wbc.configuration import CONFIG_DIR, asset_path
from h1_2_wbc.envs.interaction import hand_object_contacts
from h1_2_wbc.paths import PROJECT_DIR
from h1_2_wbc.poses import latest_migrated_pose, load_grasp_pose, quaternion_multiply, yaw_quaternion
from h1_2_wbc.tasks.motion import TaskMotion
from h1_2_wbc.transforms import quat_matrix


class GraspTask:
    def __init__(self, model, metadata, config):
        self.motion = TaskMotion(model, metadata, config)
        self.config = config
        self.cfg = config.task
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
            position[:2] = self._sample_xy(rng)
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
        for name, value in motion.settings.initial_arm.items():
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

    def _sample_xy(self, rng):
        """Draw one point from the configured placement region.

        Both shapes use uniform area density; the default ellipse removes the
        rectangular workspace's difficult diagonal corners.
        """
        region = self.cfg.object_xy_region
        center = np.asarray(region.center, dtype=float)
        if center.shape != (2,) or not np.isfinite(center).all():
            raise ValueError("task.object_xy_region center must contain two finite values")
        if region.shape == "rectangle":
            half = np.asarray(region.half_extents, dtype=float)
            if half.shape != (2,) or not np.isfinite(half).all() or np.any(half <= 0):
                raise ValueError("task.object_xy_region half_extents must be two positive finite values")
            return center + rng.uniform(-1.0, 1.0, size=2) * half
        if region.shape == "ellipse":
            radii = np.asarray(region.radii, dtype=float)
            if radii.shape != (2,) or not np.isfinite(radii).all() or np.any(radii <= 0):
                raise ValueError("task.object_xy_region radii must be two positive finite values")
            radius = np.sqrt(rng.random())  # Uniform density over the ellipse area.
            angle = rng.uniform(0.0, 2.0 * np.pi)
            return center + radius * radii * np.array([np.cos(angle), np.sin(angle)])
        raise ValueError("task.object_xy_region.shape must be rectangle or ellipse")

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
        self.grip_preload = float(self.cfg.grip_preload_rad)
        self.last_grip_recovery = state.time
        self.events = []
        self.minimum_elbow_outward_offset = motion.elbow_outward_offset(motion.data)
        # Optional calibrated eye-in-hand localization. Only the target used by
        # the saved-pose geometry is replaced; every control segment below is
        # identical whether the pose came from the simulator or from RGB-D.
        self.vision_localization = bool(self.cfg.get("initialize_at_target_source", "sim") == "vision")
        self.localization_source = "vision" if self.vision_localization else "sim"
        self.planning_object_position = None
        self.planning_object_quaternion = None
        self.localization_applied = False
        self.pose_path = None
        self.saved_pose = None
        self.saved_pose_candidates = self._load_pose_candidates() if self.cfg.use_saved_pose else []
        if not self.saved_pose_candidates:
            motion.set_grasp_hand(0)
            motion.move(np.array(self.cfg.observe))
        else:
            if self.vision_localization:
                # The zero arm posture points the eye-in-hand camera away from
                # the table. Move to the configured observation waypoint first;
                # sim mode is left unchanged and starts its saved sequence
                # immediately.
                motion.set_grasp_hand(0)
                self._configure_vision_observation_pose()
                motion.move(
                    self.vision_observe_position,
                    rotation=self.vision_observe_rotation,
                    orientation_site=True,
                )
                self.stage = "VISION_OBSERVE"
                print("saved-pose grasp: moving wrist camera to observation waypoint", flush=True)
                return
            self.planning_object_position = state.object_position.copy()
            self.planning_object_quaternion = state.object_quaternion.copy()
            self._select_saved_pose(state)
            self._configure_saved_geometry()
            motion.hold_current()
            motion.set_hand_targets(self.approach_fingers)
            self.stage = "INITIAL"
            print(
                "saved-pose grasp: "
                f"file={self.pose_path}, object Z symmetry={self.symmetry_angle:g} deg, "
                f"safe_lift={np.array2string(self.safe_lift, precision=4)}, "
                f"above_object={np.array2string(self.above_object, precision=4)}, "
                f"grasp={np.array2string(self.grasp, precision=4)}",
                flush=True,
            )

    def _configure_saved_geometry(self):
        """Derive the saved-pose grasp geometry. Pure geometry, no control."""
        self.above_object = self.grasp + np.array([0.0, 0.0, self.cfg.safe_transit_clearance])
        # SAFE_LIFT previously retargeted the very same point as
        # above_object, so the arm settled twice during one transit and the
        # second wait cost 10-20 s. The elbow-open hold already establishes
        # the clear transit posture, so the arm now goes straight there.
        self.safe_lift = self.above_object.copy()
        self.test_lift = self.grasp + np.array([0.0, 0.0, self.cfg.test_lift_height])
        self.lift = self.grasp + np.array([0.0, 0.0, self.cfg.lift_height])
        self.localization_applied = True

    def _tick_localizing(self, elapsed):
        """Replace position and orientation from RGB-D, then run the unchanged sequence."""
        cfg = self.cfg
        observation = self.state.object_observation
        if observation:
            self.position = observation["position"].copy()
            quaternion = np.asarray(observation.get("quaternion"), dtype=float)
            if quaternion.shape != (4,) or not np.isfinite(quaternion).all():
                self.fail("RGB-D object observation did not provide a valid orientation")
                return
            quaternion /= np.linalg.norm(quaternion)
            yaw = float(observation["yaw_rad"])
            self.planning_object_position = self.position.copy()
            self.planning_object_quaternion = quaternion.copy()
            print(
                "calibrated RGB-D object pose: "
                f"position={np.array2string(self.position, precision=4)}, "
                f"yaw={np.degrees(yaw):.2f} deg, "
                f"quaternion={np.array2string(quaternion, precision=5)}",
                flush=True,
            )
            self.state = replace(
                self.state,
                object_position=self.position.copy(),
                object_quaternion=quaternion.copy(),
            )
            self._select_saved_pose(self.state)
            self._configure_saved_geometry()
            # Return to the exact same arm state used by sim mode. The camera
            # excursion is only a localization prelude; the grasp sequence
            # itself therefore starts from identical joint positions.
            initial_by_name = dict(zip(self.initial_robot_joint_names, self.initial_robot_joint_position))
            self.vision_initial_arm = {
                self.motion.names[index]: float(initial_by_name[self.motion.names[index]])
                for index in self.motion.arm
            }
            self.motion.set_hand_targets(self.approach_fingers)
            self.motion.move_arm_joints(self.vision_initial_arm)
            self.transition("RETURN_INITIAL")
            print(
                "vision localization injected into saved-pose grasp: "
                f"file={self.pose_path}, object Z symmetry={self.symmetry_angle:g} deg, "
                f"safe_lift={np.array2string(self.safe_lift, precision=4)}, "
                f"above_object={np.array2string(self.above_object, precision=4)}, "
                f"grasp={np.array2string(self.grasp, precision=4)}",
                flush=True,
            )
        elif elapsed > cfg.vision_observe_timeout:
            self.fail("Wrist camera cannot detect the red block from the observation waypoint")

    def _vision_observation_ready(self):
        """Require the eye-in-hand waypoint to settle before capturing RGB-D."""
        motion = self.motion
        error = float(np.linalg.norm(
            motion.data.site("grasp_site").xpos - self.vision_observe_position
        ))
        measured = motion.data.qpos[motion.qadr[motion.arm]]
        joint_error = float(np.max(np.abs(measured - motion.target[motion.arm])))
        dof = motion.model.jnt_dofadr[motion.jids[motion.arm]]
        speed = float(np.max(np.abs(motion.data.qvel[dof])))
        return (
            error <= self.cfg.vision_observe_position_tolerance
            and joint_error <= np.deg2rad(self.cfg.joint_tolerance_deg)
            and speed <= np.deg2rad(self.cfg.speed_tolerance_deg_s)
        )

    def _configure_vision_observation_pose(self):
        """Convert a desired world camera pose into the grasp-site IK target."""
        motion = self.motion
        hand_eye = self.config.perception.hand_eye
        reference = motion.model.body(hand_eye.reference_body).id
        site = motion.model.site("grasp_site").id
        reference_rotation = motion.data.xmat[reference].reshape(3, 3)
        site_rotation = motion.data.site_xmat[site].reshape(3, 3)
        reference_to_site_rotation = reference_rotation.T @ site_rotation
        reference_to_site_translation = reference_rotation.T @ (
            motion.data.site_xpos[site] - motion.data.xpos[reference]
        )
        reference_to_camera_rotation = quat_matrix(np.asarray(hand_eye.quaternion_wxyz, dtype=float))
        reference_to_camera_translation = np.asarray(hand_eye.translation, dtype=float)
        desired_camera_rotation = np.asarray(self.cfg.vision_camera_rotation, dtype=float)
        desired_camera_position = np.asarray(self.cfg.vision_camera_position, dtype=float)
        if desired_camera_rotation.shape != (3, 3) or desired_camera_position.shape != (3,):
            raise ValueError("Vision camera observation pose must contain a 3-vector and 3x3 rotation")
        desired_reference_rotation = desired_camera_rotation @ reference_to_camera_rotation.T
        self.vision_observe_rotation = desired_reference_rotation @ reference_to_site_rotation
        self.vision_observe_position = desired_camera_position + desired_reference_rotation @ (
            reference_to_site_translation - reference_to_camera_translation
        )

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
            pose = load_grasp_pose(path)
            if pose.editor_pose and set(pose.open_fingers) != expected_joints:
                raise ValueError(f"Editor pose must contain the six active right-hand joints: {path}")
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
        """Grasp poses made interchangeable by the object's 180 deg symmetry."""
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
        for angle in angles:
            object_q = quaternion_multiply(state.object_quaternion, yaw_quaternion(np.deg2rad(angle)))
            position = (
                state.object_position
                + quat_matrix(object_q) @ pose.wrist_position_in_object
                + world_position_offset
            )
            rotation = quat_matrix(quaternion_multiply(object_q, pose.wrist_quaternion_in_object))
            yield angle % 360.0, position, rotation

    def _initial_grasp_rotation(self):
        """The robot's initial grasp orientation, which both candidates are compared to."""
        rotation = self.cfg.get("initial_rotation")
        if rotation is None:
            return None
        matrix = np.asarray(rotation, dtype=float)
        if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
            raise ValueError("task.initial_rotation must be a finite 3x3 matrix")
        return matrix

    def _select_saved_pose(self, state, *, verbose=True):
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
                rotation_error = Rotation.from_matrix(reference.T @ rotation).magnitude()
                position_error = np.linalg.norm(position - reference_position)
                score = rotation_error + position_weight * position_error
                within_limit = (
                    max_rotation_error_deg is None
                    or np.degrees(rotation_error) <= max_rotation_error_deg
                )
                (
                    reachable,
                    ik_position_error,
                    ik_rotation_error,
                    thumb_outward_margin,
                    thumb_path_clearance,
                    hand_path_clearance,
                ) = self._candidate_ik_reachable(
                    position,
                    rotation,
                    approach_thumb_yaw,
                )
                path_safe = hand_path_clearance >= minimum_hand_clearance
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
                    )
                )
                if verbose:
                    print(
                        "grasp candidate: "
                        f"file={path.name}, symmetry={angle:g} deg, "
                        f"reachable={reachable}, within_rotation_limit={within_limit}, "
                        f"ik_error={ik_position_error:.3f} m/"
                        f"{np.degrees(ik_rotation_error):.1f} deg, "
                        f"thumb_path_clearance={thumb_path_clearance:.3f} m, "
                        f"hand_path_clearance={hand_path_clearance:.3f} m, "
                        f"score={selection_score:.3f}",
                        flush=True,
                    )
        safe_reachable = [
            candidate
            for candidate in candidates
            if candidate[0] and candidate[1] and candidate[2]
        ]
        if not safe_reachable:
            raise RuntimeError(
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
        ) = selected
        self.pose_path = path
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

    def _candidate_ik_reachable(
        self,
        grasp_position,
        grasp_rotation,
        approach_thumb_yaw,
    ):
        """Preflight poses and the open-hand approach path."""
        motion = self.motion
        qpos = motion.data.qpos.copy()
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
        position_error = rotation_error = 0.0
        minimum_clearance = np.inf
        minimum_outward = np.inf
        arm_solutions = [qpos[motion.ik.qadr].copy()]
        for target in (above, np.asarray(grasp_position, dtype=float)):
            try:
                solution = motion.ik.solve(
                    qpos,
                    target,
                    np.asarray(grasp_rotation, dtype=float),
                    "grasp_site",
                    True,
                )
            except RuntimeError:
                return False, np.inf, np.inf, -np.inf, -np.inf, -np.inf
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
        thumb_path_clearance, hand_path_clearance = self._hand_approach_clearance(
            qpos,
            arm_solutions,
            np.asarray(grasp_position, dtype=float),
        )
        return (
            reachable,
            position_error,
            rotation_error,
            thumb_outward_margin,
            thumb_path_clearance,
            hand_path_clearance,
        )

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
        return thumb_minimum, hand_minimum

    def transition(self, stage):
        self.stage, self.start = stage, self.state.time
        self.events.append({"time": round(self.start, 3), "stage": stage})
        print(f"[{self.start:5.2f}s] grasp: {stage}", flush=True)

    def fail(self, reason):
        self.finished = True
        self.success = False
        self.reason = reason
        self.transition("FAILED")

    def camera_request(self, state):
        if (
            self.stage == "VISION_OBSERVE"
            and state.time - self.start > self.cfg.observe_delay
            and self._vision_observation_ready()
        ):
            return "object", True
        if self.saved_pose_candidates:
            return None, False
        elapsed = state.time - self.start
        if self.stage == "OBSERVE" and elapsed > self.cfg.observe_delay:
            return "object", False
        if self.stage == "PREGRASP" and elapsed > self.cfg.pregrasp_seconds:
            return "object", True
        return None, False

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
            if self.stage == "VISION_OBSERVE":
                self._tick_localizing(elapsed)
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

    def _move_saved(self, position):
        self.motion.move(position, rotation=self.grasp_rotation, orientation_site=True)

    def _ramp_move_saved(self, start, end, elapsed, duration):
        """Publish a linear Cartesian ramp."""
        if self.motion.ik_method == "solve_then_interpolate":
            # The one-shot method solves the final waypoint once. Re-publishing
            # intermediate Cartesian points would turn it back into repeated IK.
            self._move_saved(end)
            return
        phase = np.clip(elapsed / duration, 0.0, 1.0)
        self._move_saved(start + phase * (end - start))

    def _linear_close_saved_hand(self, elapsed):
        """Linearly interpolate all active fingers from open to closed."""
        phase = np.clip(elapsed / self.cfg.close_seconds, 0.0, 1.0)
        blend = phase
        opened = self.approach_fingers
        closed = self.closed_fingers
        targets = {
            name: float(opened.get(name, 0.0) + blend * (closed.get(name, 0.0) - opened.get(name, 0.0)))
            for name in set(opened) | set(closed)
        }
        self.motion.set_hand_targets(targets)

    def _motion_ready(self, target, position_tolerance=None, orientation_tolerance_deg=None):
        w, cfg = self.motion, self.cfg
        tolerance = cfg.position_tolerance if position_tolerance is None else position_tolerance
        angle = cfg.orientation_tolerance_deg if orientation_tolerance_deg is None else orientation_tolerance_deg
        site_error = float(np.linalg.norm(w.data.site("grasp_site").xpos - target))
        site_rotation = w.data.site("grasp_site").xmat.reshape(3, 3)
        orientation_error = Rotation.from_matrix(self.grasp_rotation @ site_rotation.T).magnitude()
        measured = w.data.qpos[w.qadr[w.arm]]
        joint_error = float(np.max(np.abs(measured - w.target[w.arm])))
        dof = w.model.jnt_dofadr[w.jids[w.arm]]
        speed = float(np.max(np.abs(w.data.qvel[dof])))
        return (
            site_error <= tolerance
            and orientation_error <= np.deg2rad(angle)
            and joint_error <= np.deg2rad(cfg.joint_tolerance_deg)
            and speed <= np.deg2rad(cfg.speed_tolerance_deg_s)
        )

    def _close_diagnostics(self):
        w, state = self.motion, self.state
        site = w.data.site("grasp_site").xpos.copy()
        hand_contacts = [
            c for c in state.contacts if "object" in c[:2] and any(name.startswith("right_") for name in c[:2])
        ]
        active = {
            w.names[i]: {
                "measured": round(float(w.data.qpos[w.qadr[i]]), 4),
                "target": round(float(w.target[i]), 4),
            }
            for i in w.hand
        }
        print(
            "grasp close diagnostics:\n"
            f"  site={np.array2string(site, precision=4)}, target={np.array2string(self.grasp, precision=4)}, "
            f"error_mm={np.linalg.norm(site - self.grasp) * 1000:.1f}\n"
            f"  active_fingers={active}\n"
            f"  object_contacts={hand_contacts}",
            flush=True,
        )

    def _stable_grasp_contacts(self):
        """Require a loaded thumb plus multiple distinct opposing fingers."""
        loaded = [
            name for name, force in hand_object_contacts(self.state.contacts) if force >= self.cfg.grasp_contact_force
        ]
        thumb = any("thumb" in name for name in loaded)
        fingers = {digit for digit in ("index", "middle", "ring", "little") if any(digit in name for name in loaded)}
        return thumb and len(fingers) >= self.cfg.min_finger_contacts

    def _recover_grip(self):
        """Increase preload slowly only when lift tracking indicates slip."""
        cfg = self.cfg
        if self.state.time - self.last_grip_recovery < cfg.grip_recovery_interval:
            return
        self.last_grip_recovery = self.state.time
        new_preload = min(self.grip_preload + cfg.grip_recovery_step_rad, cfg.max_grip_preload_rad)
        if new_preload <= self.grip_preload:
            return
        self.grip_preload = new_preload
        self.motion.hold_grasp_from_current(
            self.approach_fingers,
            self.closed_fingers,
            self.grip_preload,
        )
        print(f"[{self.state.time:5.2f}s] grasp: preload -> {self.grip_preload:.4f} rad", flush=True)

    def _tick_saved(self, elapsed):
        """Run the previously validated pose-based grasp in the new runtime."""
        cfg, w, state = self.cfg, self.motion, self.state
        if self.stage == "RETURN_INITIAL":
            indices = [w.names.index(name) for name in self.vision_initial_arm]
            joint_error = max(
                abs(w.data.qpos[w.qadr[index]] - self.vision_initial_arm[w.names[index]])
                for index in indices
            )
            speed = max(abs(w.data.qvel[w.model.jnt_dofadr[w.jids[index]]]) for index in indices)
            if (
                joint_error <= np.deg2rad(cfg.joint_tolerance_deg)
                and speed <= np.deg2rad(cfg.speed_tolerance_deg_s)
            ):
                w.hold_current()
                w.set_hand_targets(self.approach_fingers)
                self.transition("INITIAL")
            elif elapsed > cfg.vision_return_timeout:
                self.fail("Arm did not return to the common sim/vision initial posture")
        elif self.stage == "INITIAL":
            if elapsed > cfg.initial_hold_seconds:
                w.set_hand_targets(self.approach_fingers)
                w.move_arm_joints(cfg.prepare_arm)
                self.transition("ELBOW_OPEN")
        elif self.stage == "ELBOW_OPEN":
            indices = [w.names.index(name) for name in cfg.prepare_arm]
            angle_error = max(abs(w.data.qpos[w.qadr[i]] - cfg.prepare_arm[w.names[i]]) for i in indices)
            speed = max(abs(w.data.qvel[w.model.jnt_dofadr[w.jids[i]]]) for i in indices)
            if (elapsed > cfg.elbow_open_seconds and angle_error < np.deg2rad(cfg.joint_tolerance_deg)
                    and speed < np.deg2rad(cfg.speed_tolerance_deg_s)):
                self._move_saved(self.safe_lift)
                self.transition("SAFE_LIFT")
            elif elapsed > cfg.motion_timeout:
                self.fail("Elbow opening did not converge")
        elif self.stage == "SAFE_LIFT":
            # Transit waypoint: only the coarse approach is waited for here,
            # because ABOVE_OBJECT repeats the same target and settles it.
            if elapsed > cfg.safe_lift_seconds and self._motion_ready(
                self.safe_lift,
                position_tolerance=cfg.transit_tolerance,
                orientation_tolerance_deg=cfg.transit_orientation_tolerance_deg,
            ):
                self._move_saved(self.above_object)
                self.transition("ABOVE_OBJECT")
            elif elapsed > cfg.motion_timeout:
                site = w.data.site("grasp_site")
                pos_error = np.linalg.norm(site.xpos - self.safe_lift)
                rot_error = Rotation.from_matrix(self.grasp_rotation @ site.xmat.reshape(3, 3).T).magnitude()
                self.fail(f"Safe lift pose did not converge: {pos_error:.3f} m, {np.degrees(rot_error):.1f} deg")
        elif self.stage == "ABOVE_OBJECT":
            if elapsed > cfg.above_object_seconds and self._motion_ready(self.above_object):
                self._move_saved(self.grasp)
                self.transition("DESCEND")
            elif elapsed > cfg.motion_timeout:
                self.fail("Above-object pose did not converge")
        elif self.stage == "DESCEND":
            if elapsed > cfg.descent_seconds and self._motion_ready(self.grasp):
                self.contact_frames = 0
                self.transition("CLOSE")
            elif elapsed > cfg.motion_timeout:
                self.fail("Vertical descent did not converge")
        elif self.stage == "CLOSE":
            self._linear_close_saved_hand(elapsed)
            self.contact_frames = self.contact_frames + 1 if self._stable_grasp_contacts() else 0
            required = max(1, round(cfg.contact_confirm_seconds * self.config.simulation.control_hz))
            earliest_lift = cfg.close_seconds * cfg.min_close_fraction_before_lift
            if elapsed >= earliest_lift and self.contact_frames >= required:
                w.hold_grasp_from_current(
                    self.approach_fingers,
                    self.closed_fingers,
                    self.grip_preload,
                )
                self.last_grip_recovery = state.time
                self.test_lift_frames = 0
                self.transition("TEST_LIFT")
            elif elapsed > cfg.close_timeout:
                self._close_diagnostics()
                self.fail("No stable opposing thumb/finger contacts after closing")
        elif self.stage == "TEST_LIFT":
            self._ramp_move_saved(self.grasp, self.test_lift, elapsed, cfg.test_lift_seconds)
            height_ok = state.object_position[2] >= self.initial_object_z + cfg.min_test_lift
            stable = height_ok and self._stable_grasp_contacts()
            self.test_lift_frames = self.test_lift_frames + 1 if stable else 0
            required = max(1, round(cfg.test_lift_confirm_seconds * self.config.simulation.control_hz))
            if elapsed >= cfg.test_lift_seconds and self.test_lift_frames >= required:
                self.transition("LIFT")
            elif elapsed >= cfg.test_lift_seconds + cfg.test_lift_retry_delay_seconds:
                if self.test_lift_retries < cfg.max_test_lift_retries:
                    # Once the hand has risen without the object, squeezing at
                    # the elevated pose cannot restore contact. Return to the
                    # grasp height, add preload, settle, and retry instead.
                    self.test_lift_retries += 1
                    self.grip_preload = min(
                        self.grip_preload + cfg.test_lift_retry_preload_rad,
                        cfg.max_grip_preload_rad,
                    )
                    w.hold_grasp_from_current(
                        self.approach_fingers,
                        self.closed_fingers,
                        self.grip_preload,
                    )
                    self._move_saved(self.grasp)
                    self.transition("REGRASP_LOWER")
                else:
                    self.fail("Object did not establish a stable loaded grip during test lift")
            elif elapsed >= cfg.test_lift_seconds and not stable:
                self._recover_grip()
        elif self.stage == "REGRASP_LOWER":
            self._ramp_move_saved(self.test_lift, self.grasp, elapsed, cfg.regrasp_lower_seconds)
            if elapsed >= cfg.regrasp_lower_seconds and self._motion_ready(self.grasp):
                w.hold_arm_current()
                w.reset_grasp_hold()
                w.set_hand_targets(self.approach_fingers)
                self.contact_frames = 0
                self.last_grip_recovery = state.time
                self.transition("REGRASP_OPEN")
            elif elapsed > cfg.regrasp_timeout:
                self.fail("Arm did not return to the grasp pose for test-lift retry")
        elif self.stage == "REGRASP_OPEN":
            # Reopening is essential: lowering a still-closed hand does not
            # put a slipped object back between the opposing fingers.
            w.set_hand_targets(self.approach_fingers)
            if elapsed >= cfg.regrasp_open_seconds:
                self.contact_frames = 0
                self.transition("CLOSE")
        elif self.stage == "LIFT":
            self._ramp_move_saved(self.test_lift, self.lift, elapsed, cfg.lift_seconds)
            phase = np.clip(elapsed / cfg.lift_seconds, 0.0, 1.0)
            expected_lift = cfg.test_lift_height + phase * (cfg.lift_height - cfg.test_lift_height)
            actual_lift = state.object_position[2] - self.initial_object_z
            if actual_lift < 0.6 * expected_lift or not self._stable_grasp_contacts():
                self._recover_grip()
            if elapsed >= cfg.lift_seconds:
                self.transition("HOLD")
        elif self.stage == "HOLD":
            if state.object_position[2] > self.initial_object_z + cfg.min_lift and self._stable_grasp_contacts():
                self.hold_time += 1.0 / self.config.simulation.control_hz
            else:
                self.hold_time = 0.0
                self._recover_grip()
            if self.hold_time >= cfg.hold_seconds:
                self.success = self.finished = True
                self.transition("DONE")
            elif elapsed > cfg.hold_timeout:
                self.fail("Could not sustain the configured lift and opposing contacts")
        elif self.stage == "DONE":
            lift = state.object_position[2] - self.initial_object_z
            if lift < cfg.maintenance_lift or not self._stable_grasp_contacts():
                self._recover_grip()

    def act(self, state):
        """Read one observation and return joint position targets."""
        self.tick(state)
        try:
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


def run(config):
    if config.task.name != "grasp":
        raise ValueError("Grasp experiment requires task=grasp; use experiments.newton_switch for switch")
    return run_experiment(config, GraspTask)


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="config")
def main(config):
    run(config)


if __name__ == "__main__":
    main()

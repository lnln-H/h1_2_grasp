"""Wrist-camera positioning, pose acquisition, and grasp approach."""

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from dataclasses import replace
from h1_2_wbc.transforms import quat_matrix


class VisionGraspMixin:
    def _set_observation_hand_shape(self, index):
        shapes = self.cfg.vision_observation_hand_shapes
        if not shapes:
            raise ValueError("At least one observation hand shape is required")
        shape = shapes[index]
        self.motion.set_grasp_hand(0)
        for name, value in shape.joints.items():
            if name not in [self.motion.names[i] for i in self.motion.hand]:
                raise ValueError(f"Observation hand shape joint is not an active hand motor: {name}")
            i = self.motion.names.index(name)
            limits = self.motion.model.jnt_range[self.motion.jids[i]]
            if not np.isfinite(value) or not limits[0] <= value <= limits[1]:
                raise ValueError(f"Observation hand shape exceeds joint limits: {name}")
            self.motion.target[i] = float(value)
        self.observation_hand_shape_index = index
        self.observation_hand_shape_started = self.state.time
        self.observation_hand_shape_events.append({
            "time_s": float(self.state.time), "shape": shape.name,
        })
        if not getattr(self, 'compact_log', False):
            print(f"observation hand shape: {shape.name}", flush=True)

    def _tick_localizing(self, elapsed):
        """Save the RGB-D pose, then prepare the arm before selecting a grasp."""
        cfg = self.cfg
        observation = self.state.object_observation
        if observation:
            # Freeze measured active hand orientation before optional preparation moves.
            self.observation_reference_rotation = self.motion.data.site('grasp_site').xmat.reshape(3, 3).copy()
            self.position = observation["position"].copy()
            quaternion = np.asarray(observation.get("quaternion"), dtype=float)
            norm = np.linalg.norm(quaternion)
            if quaternion.shape != (4,) or not np.isfinite(norm) or norm < 1e-9:
                self.fail("RGB-D object observation did not provide a valid orientation")
                return
            quaternion = quaternion / norm
            raw_quaternion = quaternion.copy()
            quaternion = self._grasp_object_quaternion(quaternion)
            raw_z_up = float(quat_matrix(raw_quaternion)[2, 2])
            rotation = quat_matrix(quaternion)
            yaw = float(np.arctan2(rotation[1, 0], rotation[0, 0]))
            if raw_z_up < 0.0 and rotation[2, 2] >= 0.0:
                if not getattr(self, 'compact_log', False):
                    print(
                        "[grasp object frame] corrected upside-down cuboid symmetry; "
                        f"local_z_dot_up={raw_z_up:.5f}->{rotation[2, 2]:.5f}; "
                        f"raw_quaternion_wxyz={np.array2string(raw_quaternion, precision=5)}",
                        flush=True,
                    )
            self.planning_object_position = self.position.copy()
            self.planning_object_quaternion = quaternion.copy()
            camera_position = observation.get('camera_position')
            self.planning_camera_position = None if camera_position is None else np.asarray(camera_position).copy()
            self.planning_observation_source = observation.get("source")
            # Physical adapters do not supply a fictional pre-observation object pose.
            if self.initial_object_z is None:
                self.initial_object_position = self.position.copy()
                self.initial_object_quaternion = quaternion.copy()
                self.initial_object_z = float(self.position[2])
            reported_position = np.asarray(observation.get('reported_position', self.position))
            reported_quaternion = np.asarray(observation.get('reported_quaternion', quaternion))
            reported_yaw = Rotation.from_quat(reported_quaternion[[1, 2, 3, 0]]).as_euler('xyz')[2]
            reported_frame = observation.get('reported_frame', observation.get('frame'))
            if not getattr(self, 'compact_log', False):
                print(
                    "calibrated RGB-D object pose: "
                    f"position={np.array2string(reported_position, precision=4)}, "
                    f"yaw={np.degrees(reported_yaw):.2f} deg, "
                    f"quaternion={np.array2string(reported_quaternion, precision=5)}"
                    + (f", frame={reported_frame}" if reported_frame else ''),
                    flush=True,
                )
            self.state = replace(
                self.state,
                object_position=self.position.copy(),
                object_quaternion=quaternion.copy(),
            )
            thumb_index = self.motion.names.index(self.motion.side + "_thumb_2_joint")
            thumb_open = float(self.motion.model.jnt_range[self.motion.jids[thumb_index], 0])
            if float(self.motion.target[thumb_index]) > thumb_open:
                self._open_observation_thumb()
            else:
                self._continue_after_observation()
        elif self.state.time - self.observation_hand_shape_started > cfg.vision_observe_timeout:
            next_shape = self.observation_hand_shape_index + 1
            if next_shape < len(cfg.vision_observation_hand_shapes):
                self._set_observation_hand_shape(next_shape)
                self.reset_pose_tracker_requested = True
            else:
                self.fail("No valid object pose received after trying all observation hand shapes; "
                          "check initial prompting, tracking and observation acceptance")

    def _continue_after_observation(self):
        if self.cfg.get('vision_return_arm') is not None:
            self._move_to_vision_chest_pose()
        elif self.cfg.get('vision_ready_position') is not None:
            self._move_to_vision_ready_pose()
        else:
            self._finish_vision_localization()

    def _open_observation_thumb(self):
        """Open the thumb and continue without a separate timed wait."""
        motion = self.motion
        index = motion.names.index(self.motion.side + "_thumb_2_joint")
        goal = float(motion.model.jnt_range[motion.jids[index], 0])
        motion.hold_arm_current()
        motion.set_hand_targets({self.motion.side + "_thumb_2_joint": goal})
        if not getattr(self, 'compact_log', False):
            print('saved-pose grasp: opening observation thumb; continuing without timed wait', flush=True)
        self._continue_after_observation()

    def _move_to_vision_chest_pose(self):
        """Freeze localization, return to a joint-space chest pose, then plan."""
        motion = self.motion
        positions = self.cfg.vision_return_arm
        expected = {motion.names[i] for i in motion.arm}
        if set(positions) != expected:
            raise ValueError('vision_return_arm must contain all seven active arm joints')
        for name, value in positions.items():
            i = motion.names.index(name)
            low, high = motion.model.jnt_range[motion.jids[i]]
            if not np.isfinite(value) or not low <= value <= high:
                raise ValueError(f'Chest preparation exceeds joint limits: {name}')
        self._move_clear_arm_joints(positions)
        self.transition('VISION_RETURN_CHEST')
        if not getattr(self, 'compact_log', False):
            print('saved-pose grasp: returning to chest preparation before grasp selection', flush=True)

    def _move_to_vision_ready_pose(self):
        """Retreat after localization before selecting the approach path."""
        position = np.asarray(self.cfg.vision_ready_position, dtype=float)
        rotation = np.asarray(self.cfg.vision_ready_hand_rotation, dtype=float)
        if position.shape != (3,) or not np.isfinite(position).all():
            raise ValueError("Vision ready position must be a finite world XYZ")
        if (
            rotation.shape != (3, 3) or not np.isfinite(rotation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(rotation), 1.0)
        ):
            raise ValueError("Vision ready hand rotation must be a proper rotation matrix")
        hand = self.motion.data.body(self.motion.side + "_base_link").xmat.reshape(3, 3)
        site = self.motion.data.site("grasp_site").xmat.reshape(3, 3)
        self.vision_ready_position = position
        self.vision_ready_rotation = rotation @ hand.T @ site
        self.motion.move(position, rotation=self.vision_ready_rotation, orientation_site=True)
        self.transition("VISION_READY")

    def _tick_vision_ready(self, elapsed):
        if self._motion_ready(
            self.vision_ready_position, rotation=self.vision_ready_rotation,
            orientation_tolerance_deg=15.0,
        ):
            self.motion.hold_arm_current()
            self._finish_vision_localization()
        elif elapsed > self.cfg.vision_return_timeout:
            self.fail("Palm-down preparation pose did not converge after observation")

    def _finish_vision_localization(self):
        """Select and preflight using the measured arm pose after preparation."""
        self._select_saved_pose(replace(
            self.state,
            object_position=self.planning_object_position.copy(),
            object_quaternion=self.planning_object_quaternion.copy(),
        ))
        self._configure_saved_geometry()
        # Use the measured posture after observation/preparation for both
        # preflight and the executed approach.
        self.motion.set_hand_targets(self.approach_fingers)
        if self.cfg.get("vision_direct_approach", False):
            self._move_saved(self.above_object, pregrasp_motion=True)
            self.transition("ABOVE_OBJECT")
        else:
            self.motion.move_arm_joints(self.vision_initial_arm)
            self.transition("RETURN_INITIAL")
        if not getattr(self, 'compact_log', False):
            print(
                "vision localization injected into saved-pose grasp: "
                f"file={self.pose_path}, object symmetry={self.symmetry_axis.upper()} {self.symmetry_angle:g} deg, "
                f"safe_lift={np.array2string(self.safe_lift, precision=4)}, "
                f"above_object={np.array2string(self.above_object, precision=4)}, "
                f"grasp={np.array2string(self.grasp, precision=4)}",
                flush=True,
            )

    def _vision_observation_ready(self):
        """Require the eye-in-hand waypoint to settle before capturing RGB-D."""
        motion = self.motion
        error = float(np.linalg.norm(
            motion.data.site("grasp_site").xpos - self.vision_observe_position
        ))
        measured = motion.data.qpos[motion.qadr[motion.arm]]
        joint_goal = (motion.target[motion.arm] if self.cfg.get("vision_observation_arm") is None
                      else np.array([self.cfg.vision_observation_arm[motion.names[i]] for i in motion.arm]))
        joint_error = float(np.max(np.abs(measured - joint_goal)))
        dof = motion.model.jnt_dofadr[motion.jids[motion.arm]]
        speed = float(np.max(np.abs(motion.data.qvel[dof])))
        hand = motion.hand
        hand_error = np.max(np.abs(motion.data.qpos[motion.qadr[hand]] - motion.target[hand]))
        ready = (
            error <= self.cfg.vision_observe_position_tolerance
            and joint_error <= np.deg2rad(self.cfg.joint_tolerance_deg)
            and speed <= np.deg2rad(self.cfg.speed_tolerance_deg_s)
            and (not self.cfg.get('hand_feedback_checks_enabled', True)
                 or hand_error <= np.deg2rad(self.cfg.joint_tolerance_deg))
        )
        if not self.cfg.get('motion_feedback_checks_enabled', True):
            ready = self._command_motion_ready()
        self.vision_observation_diagnostics = {
            'ready': bool(ready), 'position_error_m': round(error, 5),
            'position_limit_m': float(self.cfg.vision_observe_position_tolerance),
            'arm_error_deg': round(float(np.degrees(joint_error)), 3),
            'hand_error_deg': round(float(np.degrees(hand_error)), 3),
            'hand_feedback_checks_enabled': bool(self.cfg.get('hand_feedback_checks_enabled', True)),
            'motion_feedback_checks_enabled': bool(self.cfg.get('motion_feedback_checks_enabled', True)),
            'joint_limit_deg': float(self.cfg.joint_tolerance_deg),
            'arm_speed_deg_s': round(float(np.degrees(speed)), 3),
            'speed_limit_deg_s': float(self.cfg.speed_tolerance_deg_s),
        }
        return ready

    def _configure_vision_observation_pose(self):
        """Convert a desired world camera pose into the grasp-site IK target."""
        motion = self.motion
        joint_pose = self.cfg.get("vision_observation_arm")
        if joint_pose is not None:
            names = [motion.names[i] for i in motion.arm]
            if set(joint_pose) != set(names):
                raise ValueError("vision_observation_arm must specify exactly all seven active arm joints")
            probe = mujoco.MjData(motion.model)
            probe.qpos[:] = motion.data.qpos
            for i in motion.arm:
                value = float(joint_pose[motion.names[i]])
                if not np.isfinite(value) or not (motion.model.jnt_range[motion.jids[i], 0]
                                                  <= value <= motion.model.jnt_range[motion.jids[i], 1]):
                    raise ValueError(f"Invalid observation joint target: {motion.names[i]}")
                probe.qpos[motion.qadr[i]] = value
            mujoco.mj_forward(motion.model, probe)
            self.vision_observe_rotation = probe.site("grasp_site").xmat.reshape(3, 3).copy()
            self.vision_observe_position = probe.site("grasp_site").xpos.copy()
            return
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
        look_at = self.cfg.get("vision_camera_look_at")
        if look_at is not None:
            look_at = np.asarray(look_at, dtype=float)
            if look_at.shape != (3,) or not np.isfinite(look_at).all():
                raise ValueError("Camera look-at target must be a finite world XYZ")
            backward = desired_camera_position - look_at
            norm = np.linalg.norm(backward)
            if norm < 1e-6:
                raise ValueError("Camera position and look-at target must differ")
            backward /= norm
            right = np.cross([0.0, 0.0, 1.0], backward)
            if np.linalg.norm(right) < 1e-6:
                raise ValueError("Use vision_camera_rotation for a vertical camera view")
            right /= np.linalg.norm(right)
            up = np.cross(backward, right)
            desired_camera_rotation = np.column_stack((right, up, backward))
        if desired_camera_rotation.shape != (3, 3) or desired_camera_position.shape != (3,):
            raise ValueError("Vision camera observation pose must contain a 3-vector and 3x3 rotation")
        desired_reference_rotation = desired_camera_rotation @ reference_to_camera_rotation.T
        self.vision_observe_rotation = desired_reference_rotation @ reference_to_site_rotation
        self.vision_observe_position = desired_camera_position + desired_reference_rotation @ (
            reference_to_site_translation - reference_to_camera_translation
        )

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

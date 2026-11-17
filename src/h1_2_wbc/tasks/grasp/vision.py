"""Wrist-camera positioning, pose acquisition, and return to grasp posture."""

import numpy as np
from dataclasses import replace
from h1_2_wbc.transforms import quat_matrix


class VisionGraspMixin:
    def _tick_localizing(self, elapsed):
        """Replace position and orientation from RGB-D, then run the unchanged sequence."""
        cfg = self.cfg
        observation = self.state.object_observation
        if observation:
            self.position = observation["position"].copy()
            quaternion = np.asarray(observation.get("quaternion"), dtype=float)
            norm = np.linalg.norm(quaternion)
            if quaternion.shape != (4,) or not np.isfinite(norm) or norm < 1e-9:
                self.fail("RGB-D object observation did not provide a valid orientation")
                return
            quaternion = quaternion / norm
            yaw = float(observation["yaw_rad"])
            self.planning_object_position = self.position.copy()
            self.planning_object_quaternion = quaternion.copy()
            self.planning_observation_source = observation.get("source")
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

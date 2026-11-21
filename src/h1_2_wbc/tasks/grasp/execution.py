"""Execute the saved grasp stages and verify contact and lift."""

import numpy as np
from scipy.spatial.transform import Rotation
from h1_2_wbc.envs.interaction import hand_object_contacts


class GraspExecutionMixin:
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

    def _move_saved(self, position):
        reference = None
        if self.saved_arm_plan is not None and self.motion.ik_method == "solve_then_interpolate":
            endpoints, metrics = self.saved_arm_plan
            targets = (self.above_object, self.grasp, self.test_lift, self.lift)
            for endpoint, target, label in zip(endpoints, targets, ("above", "close", "test_lift", "lift")):
                if np.array_equal(position, target):
                    reference = endpoint
                    if self.grasp_ik_backend == "curobo":
                        if not self.curobo_paths_executed or self.curobo_paths_executed[-1]["target"] != label:
                            self.curobo_paths_executed.append({"target": label, **metrics})
                    break
        self.motion.move(position, rotation=self.grasp_rotation, orientation_site=True, posture_reference=reference)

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

    def _motion_ready(self, target, position_tolerance=None, orientation_tolerance_deg=None, *, rotation=None):
        w, cfg = self.motion, self.cfg
        tolerance = cfg.position_tolerance if position_tolerance is None else position_tolerance
        angle = cfg.orientation_tolerance_deg if orientation_tolerance_deg is None else orientation_tolerance_deg
        site_error = float(np.linalg.norm(w.data.site("grasp_site").xpos - target))
        site_rotation = w.data.site("grasp_site").xmat.reshape(3, 3)
        goal_rotation = self.grasp_rotation if rotation is None else rotation
        orientation_error = Rotation.from_matrix(goal_rotation @ site_rotation.T).magnitude()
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

    def _restart_vision_grasp(self, reason):
        if (
            not self.vision_localization
            or self.config.controller.standing.enabled
            or not self.config.perception.pose_tracker.enabled
            or len(self.vision_retry_events) >= self.cfg.get("vision_grasp_retries", 0)
        ):
            self.fail(reason)
            return
        self.vision_retry_events.append({"time_s": self.state.time, "reason": reason})
        if self.cfg.get("prefer_opposite_grasp_on_retry", False):
            self.failed_grasp_rotation = self.grasp_rotation.copy()
        self.motion.hold_arm_current()
        self.motion.reset_grasp_hold()
        self.motion.set_hand_targets(self.approach_fingers)
        self.transition("VISION_RETRY_OPEN")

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
        """Dispatch the current stage once, even if its handler changes it."""
        stage = self.stage
        if stage in ("RETURN_INITIAL", "INITIAL", "ELBOW_OPEN", "SAFE_LIFT", "ABOVE_OBJECT", "DESCEND"):
            self._tick_approach(elapsed)
        elif stage == "CLOSE":
            self._tick_grip(elapsed)
        elif stage in ("VISION_RETRY_OPEN", "VISION_RETRY_RETREAT", "TEST_LIFT", "REGRASP_LOWER", "REGRASP_OPEN"):
            self._tick_reobserve(elapsed)
        elif stage in ("LIFT", "HOLD", "DONE"):
            self._tick_lift(elapsed)

    def _tick_approach(self, elapsed):
        cfg, w = self.cfg, self.motion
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
                if w.ik_method == "solve_then_interpolate":
                    self._move_saved(self.grasp)
                self.transition("DESCEND")
            elif elapsed > cfg.motion_timeout:
                self.fail("Above-object pose did not converge")
        elif self.stage == "DESCEND":
            if w.ik_method == "incremental":
                self._ramp_move_saved(self.above_object, self.grasp, elapsed, cfg.descent_seconds)
            if elapsed > cfg.descent_seconds and self._motion_ready(self.grasp):
                self.contact_frames = 0
                self.transition("CLOSE")
            elif elapsed > cfg.motion_timeout:
                self.fail("Vertical descent did not converge")

    def _tick_grip(self, elapsed):
        cfg, w, state = self.cfg, self.motion, self.state
        if self.stage == "CLOSE":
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
                self._restart_vision_grasp("No stable opposing thumb/finger contacts after closing")

    def _tick_reobserve(self, elapsed):
        cfg, w, state = self.cfg, self.motion, self.state
        if self.stage == "VISION_RETRY_OPEN":
            if elapsed >= cfg.regrasp_open_seconds:
                # Lift from the measured hand position before moving the camera.
                site = w.data.site("grasp_site")
                self.vision_retreat = site.xpos.copy()
                self.vision_retreat_rotation = site.xmat.reshape(3, 3).copy()
                self.vision_retreat[2] = max(self.above_object[2], self.vision_retreat[2])
                w.move(self.vision_retreat, rotation=self.vision_retreat_rotation, orientation_site=True)
                self.transition("VISION_RETRY_RETREAT")
        elif self.stage == "VISION_RETRY_RETREAT":
            if self._motion_ready(self.vision_retreat, rotation=self.vision_retreat_rotation):
                self.contact_frames = self.test_lift_frames = self.test_lift_retries = 0
                self.grip_preload = float(cfg.grip_preload_rad)
                self.localization_applied = False
                self.reset_pose_tracker_requested = True
                w.move(self.vision_observe_position, rotation=self.vision_observe_rotation, orientation_site=True)
                self.transition("VISION_OBSERVE")
            elif elapsed > cfg.motion_timeout:
                self.fail("Could not retreat before restarting FoundationPose observation")
        elif self.stage == "TEST_LIFT":
            self._ramp_move_saved(self.grasp, self.test_lift, elapsed, cfg.test_lift_seconds)
            height_ok = state.object_position[2] >= self.initial_object_z + cfg.min_test_lift
            stable = height_ok and self._stable_grasp_contacts()
            self.test_lift_frames = self.test_lift_frames + 1 if stable else 0
            required = max(1, round(cfg.test_lift_confirm_seconds * self.config.simulation.control_hz))
            if elapsed >= cfg.test_lift_seconds and self.test_lift_frames >= required:
                self.transition("LIFT")
            elif elapsed >= cfg.test_lift_seconds + cfg.test_lift_retry_delay_seconds:
                self.test_lift_diagnostics.append({
                    "time_s": state.time,
                    "object_rise_m": float(state.object_position[2] - self.initial_object_z),
                    "height_ok": bool(height_ok),
                    "opposing_contacts_stable_now": bool(self._stable_grasp_contacts()),
                    "consecutive_loaded_frames": self.test_lift_frames,
                    "required_loaded_frames": required,
                })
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
                    self._restart_vision_grasp("Object did not establish a stable loaded grip during test lift")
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
                self._restart_vision_grasp("Arm did not return to the grasp pose for test-lift retry")
        elif self.stage == "REGRASP_OPEN":
            # Reopening is essential: lowering a still-closed hand does not
            # put a slipped object back between the opposing fingers.
            w.set_hand_targets(self.approach_fingers)
            if elapsed >= cfg.regrasp_open_seconds:
                self.contact_frames = 0
                self.transition("CLOSE")

    def _tick_lift(self, elapsed):
        cfg, w, state = self.cfg, self.motion, self.state
        if self.stage == "LIFT":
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

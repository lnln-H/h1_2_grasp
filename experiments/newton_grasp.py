"""H1-2 grasp experiment: edit the observation, approach and grasp logic here."""

import hydra
import numpy as np

from h1_2_wbc.apps.workbench import run_experiment
from h1_2_wbc.configuration import CONFIG_DIR, asset_path
from h1_2_wbc.envs.interaction import hand_object_contacts
from h1_2_wbc.poses import load_grasp_pose, quaternion_multiply, yaw_quaternion, yaw_rotation
from h1_2_wbc.transforms import quat_matrix


class GraspTask:
    def __init__(self, controller, config, state):
        self.controller = controller
        self.cfg = config.task
        self.config = config
        self.state = state
        self.initial_object_position = state.object_position.copy()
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
        self.grip_preload = float(self.cfg.grip_preload_rad)
        self.last_grip_recovery = state.time
        self.events = []
        self.saved_pose = load_grasp_pose(asset_path(self.cfg.grasp_pose)) if self.cfg.use_saved_pose else None
        if self.saved_pose is None:
            controller.set_grasp_hand(0)
            controller.move(np.array(self.cfg.observe))
        else:
            # Preserve the validated legacy grasp geometry while using the new
            # environment/controller/runtime separation.
            pose = self.saved_pose
            object_rotation = yaw_rotation(pose.recommended_block_yaw_rad)
            object_quaternion = yaw_quaternion(pose.recommended_block_yaw_rad)
            self.grasp_rotation = quat_matrix(
                quaternion_multiply(object_quaternion, pose.wrist_quaternion_in_object)
            )
            self.grasp = state.object_position + object_rotation @ pose.wrist_position_in_object
            safe_z = self.grasp[2] + self.cfg.safe_transit_clearance
            self.safe_lift = controller.data.site("grasp_site").xpos.copy()
            self.safe_lift[2] = max(self.safe_lift[2], safe_z)
            self.above_object = self.grasp + np.array([0.0, 0.0, self.cfg.safe_transit_clearance])
            self.test_lift = self.grasp + np.array([0.0, 0.0, self.cfg.test_lift_height])
            self.lift = self.grasp + np.array([0.0, 0.0, self.cfg.lift_height])
            # Start from the model's real initial posture. After a short visible
            # hold, lift vertically, traverse above the object, then descend.
            # No qpos is initialized to an IK solution.
            controller.hold_current()
            self.stage = "INITIAL"
            print(
                "legacy grasp migrated: gravity compensation enabled, "
                f"safe_lift={np.array2string(self.safe_lift, precision=4)}, "
                f"above_object={np.array2string(self.above_object, precision=4)}, "
                f"grasp={np.array2string(self.grasp, precision=4)}",
                flush=True,
            )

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
        if self.saved_pose is not None:
            return None, False
        elapsed = state.time - self.start
        if self.stage == "OBSERVE" and elapsed > self.cfg.observe_delay:
            return "object", False
        if self.stage == "PREGRASP" and elapsed > self.cfg.pregrasp_seconds:
            return "object", True
        return None, False

    def tick(self, state):
        self.state = state
        w = self.controller
        w.update(state)
        elapsed = state.time - self.start
        cfg = self.cfg
        try:
            if self.saved_pose is not None:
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
        self.controller.move(position, rotation=self.grasp_rotation, orientation_site=True)

    def _ramp_move_saved(self, start, end, elapsed, duration):
        """Publish a continuous Cartesian ramp; joint acceleration limits smooth it."""
        phase = np.clip(elapsed / duration, 0.0, 1.0)
        self._move_saved(start + phase * (end - start))

    def _smooth_close_saved_hand(self, elapsed):
        """Synchronously close all active fingers without a target-position step."""
        phase = np.clip(elapsed / self.cfg.close_seconds, 0.0, 1.0)
        blend = phase * phase * (3.0 - 2.0 * phase)
        opened = self.saved_pose.open_fingers
        closed = self.saved_pose.closed_fingers
        targets = {
            name: float(opened.get(name, 0.0) + blend * (closed.get(name, 0.0) - opened.get(name, 0.0)))
            for name in set(opened) | set(closed)
        }
        self.controller.set_hand_targets(targets)

    def _motion_ready(self, target):
        w, cfg = self.controller, self.cfg
        site_error = float(np.linalg.norm(w.data.site("grasp_site").xpos - target))
        measured = w.data.qpos[w.qadr[w.arm]]
        joint_error = float(np.max(np.abs(measured - w.target[w.arm])))
        dof = w.model.jnt_dofadr[w.jids[w.arm]]
        speed = float(np.max(np.abs(w.data.qvel[dof])))
        return (
            site_error <= cfg.position_tolerance
            and joint_error <= np.deg2rad(cfg.joint_tolerance_deg)
            and speed <= np.deg2rad(cfg.speed_tolerance_deg_s)
        )

    def _close_diagnostics(self):
        w, state = self.controller, self.state
        site = w.data.site("grasp_site").xpos.copy()
        hand_contacts = [
            c
            for c in state.contacts
            if "object" in c[:2] and any(name.startswith("right_") for name in c[:2])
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
            name
            for name, force in hand_object_contacts(self.state.contacts)
            if force >= self.cfg.grasp_contact_force
        ]
        thumb = any("thumb" in name for name in loaded)
        fingers = {
            digit
            for digit in ("index", "middle", "ring", "little")
            if any(digit in name for name in loaded)
        }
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
        self.controller.hold_grasp_from_current(
            self.saved_pose.open_fingers,
            self.saved_pose.closed_fingers,
            self.grip_preload,
        )
        print(f"[{self.state.time:5.2f}s] grasp: preload -> {self.grip_preload:.4f} rad", flush=True)

    def _tick_saved(self, elapsed):
        """Run the previously validated pose-based grasp in the new runtime."""
        cfg, w, state = self.cfg, self.controller, self.state
        if self.stage == "INITIAL":
            if elapsed > cfg.initial_hold_seconds:
                w.set_hand_targets(self.saved_pose.open_fingers)
                self._move_saved(self.safe_lift)
                self.transition("SAFE_LIFT")
        elif self.stage == "SAFE_LIFT":
            if elapsed > cfg.safe_lift_seconds and self._motion_ready(self.safe_lift):
                self._move_saved(self.above_object)
                self.transition("ABOVE_OBJECT")
            elif elapsed > cfg.motion_timeout:
                self.fail("Safe lift pose did not converge")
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
            self._smooth_close_saved_hand(elapsed)
            self.contact_frames = self.contact_frames + 1 if self._stable_grasp_contacts() else 0
            required = max(1, round(cfg.contact_confirm_seconds * self.config.simulation.control_hz))
            earliest_lift = cfg.close_seconds * cfg.min_close_fraction_before_lift
            if elapsed >= earliest_lift and self.contact_frames >= required:
                w.hold_grasp_from_current(
                    self.saved_pose.open_fingers,
                    self.saved_pose.closed_fingers,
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
            elif elapsed > cfg.test_lift_timeout:
                self.fail("Object did not establish a stable loaded grip during test lift")
            elif elapsed >= cfg.test_lift_seconds and not stable:
                self._recover_grip()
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
        return self.controller.action()

    def result_details(self, state):
        """Report grasp-specific metrics without coupling the runner to this task."""
        return {
            "initial_object_position": self.initial_object_position.tolist(),
            "object_position": state.object_position.tolist(),
            "lift_height_m": float(state.object_position[2] - self.initial_object_z),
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

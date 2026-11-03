"""H1-2 grasp experiment: edit the observation, approach and grasp logic here."""

import hydra
import numpy as np
from dataclasses import replace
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

    def reset_options(self, rng):
        """Sample the object pose used by both stages of the environment reset."""
        if not self.cfg.randomize_object:
            return {}
        try:
            joint = self.motion.model.joint("object_free")
        except KeyError as error:
            raise ValueError("Object randomization requires an object_free joint") from error
        address = self.motion.model.jnt_qposadr[joint.id]
        position = self.motion.model.qpos0[address : address + 3].copy()
        quaternion = self.motion.model.qpos0[address + 3 : address + 7].copy()
        position[:2] = self._sample_xy(rng)
        if self.cfg.randomize_object_yaw:
            low, high = (float(v) for v in self.cfg.object_yaw_range)
            if not np.isfinite([low, high]).all() or low > high:
                raise ValueError("task.object_yaw_range must be two finite ascending radians")
            # Yaw is applied to the model's initial orientation, so the reset
            # keeps the object upright whatever its rest pose is.
            quaternion = quaternion_multiply(quaternion, yaw_quaternion(rng.uniform(low, high)))
        print(
            f"random object position: {np.array2string(position, precision=4)}, "
            f"yaw: {np.degrees(2 * np.arctan2(quaternion[3], quaternion[0])):.1f} deg",
            flush=True,
        )
        return {"object_position": position, "object_quaternion": quaternion}

    def _sample_xy(self, rng):
        """Draw one point from the configured placement region.

        A rectangle covers the reachable patch of table without favouring any
        direction; the ellipse keeps older configs working as they were.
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
        # Optional calibrated eye-in-hand localization. Only the target used by
        # the saved-pose geometry is replaced; every control segment below is
        # identical whether the pose came from the simulator or from RGB-D.
        self.vision_localization = bool(self.cfg.get("initialize_at_target_source", "sim") == "vision")
        self.localization_applied = False
        self.pose_path = self._pose_path() if self.cfg.use_saved_pose else None
        self.saved_pose = load_grasp_pose(self.pose_path) if self.pose_path is not None else None
        if self.saved_pose is None:
            motion.set_grasp_hand(0)
            motion.move(np.array(self.cfg.observe))
        else:
            # Preserve the validated legacy grasp geometry while using the new
            # environment/controller/runtime separation.
            pose = self.saved_pose
            expected_joints = {motion.names[i] for i in motion.hand}
            if pose.editor_pose and set(pose.open_fingers) != expected_joints:
                raise ValueError("Editor pose must contain the six active right-hand joints")
            actual_size = 2 * motion.model.geom("object_geom").size
            if not np.allclose(pose.object_size, actual_size, atol=1e-8, rtol=0):
                raise ValueError("Saved grasp object size does not match the scene object")
            # The editor's "open" pose is the prepared grasp shape, which can
            # already be partially closed. Approach with flexion joints open.
            self.approach_fingers = {
                motion.names[i]: (
                    pose.open_fingers[motion.names[i]]
                    if "thumb_1_joint" in motion.names[i]
                    else float(motion.model.jnt_range[motion.jids[i], 0])
                )
                for i in motion.hand
            }
            self.closed_fingers = dict(pose.closed_fingers)
            for name in self.approach_fingers:
                if "thumb_1_joint" in name:
                    self.closed_fingers[name] = self.approach_fingers[name]
            if self.vision_localization:
                # Defer geometry to the first RGB-D observation; the hand is
                # already held at its initial posture until then.
                motion.hold_current()
                self.stage = "LOCALIZING"
                print("saved-pose grasp: awaiting calibrated RGB-D object position", flush=True)
                return
            self._configure_saved_geometry(state, pose)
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

    def _configure_saved_geometry(self, state, pose):
        """Derive the saved-pose grasp geometry. Pure geometry, no control."""
        motion = self.motion
        self.grasp, self.grasp_rotation, self.symmetry_angle = self._choose_grasp(state, pose)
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
        """Replace only the localization input, then run the unchanged sequence."""
        cfg = self.cfg
        observation = self.state.object_observation
        if observation:
            self.position = observation["position"].copy()
            print(
                f"calibrated RGB-D object position: {np.array2string(self.position, precision=4)}",
                flush=True,
            )
            self.state = replace(self.state, object_position=self.position.copy())
            self._configure_saved_geometry(self.state, self.saved_pose)
            # The INITIAL hold starts no earlier than the localization result,
            # so the arm has settled at its start posture before it moves.
            self.transition("INITIAL")
            print(
                "vision localization injected into saved-pose grasp: "
                f"file={self.pose_path}, object Z symmetry={self.symmetry_angle:g} deg, "
                f"safe_lift={np.array2string(self.safe_lift, precision=4)}, "
                f"above_object={np.array2string(self.above_object, precision=4)}, "
                f"grasp={np.array2string(self.grasp, precision=4)}",
                flush=True,
            )
        elif elapsed > cfg.observe_timeout:
            self.fail("Wrist camera cannot detect the red block from the initial grasp posture")


    def _pose_path(self):
        if self.cfg.grasp_pose is not None:
            requested = Path(self.cfg.grasp_pose).expanduser()
            project = PROJECT_DIR / requested
            return requested.resolve() if requested.is_absolute() else (project.resolve() if project.is_file() else asset_path(requested))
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
                    return candidate
            except (OSError, ValueError, KeyError, TypeError):
                continue
        candidate = latest_migrated_pose(source, compatible)
        if candidate is None:
            raise FileNotFoundError("No compatible right-hand editor pose found; save one with scripts/hand_grasp_editor.py or set task.grasp_pose explicitly")
        return candidate

    def _candidate_grasps(self, state, pose):
        """Grasp poses made interchangeable by the object's 180 deg symmetry."""
        base = float(self.cfg.symmetry_angle_deg)
        if base % 180.0 != 0.0:
            raise ValueError("Grasp symmetry angle must be 0 or 180 degrees")
        for angle in (base, base + 180.0):
            object_q = quaternion_multiply(state.object_quaternion, yaw_quaternion(np.deg2rad(angle)))
            position = state.object_position + quat_matrix(object_q) @ pose.wrist_position_in_object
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

    def _choose_grasp(self, state, pose):
        """Pick the symmetry-equivalent grasp nearest the robot's initial pose.

        The block turns 180 deg onto itself about its vertical axis, so both ends
        of the saved hand pose are valid grasps. The object's orientation puts
        the hand at a wrist orientation for each of them, and the one whose hand
        orientation is closer to the robot's initial grasp pose is used.
        """
        candidates = list(self._candidate_grasps(state, pose))
        if len(candidates) == 1:
            angle, position, rotation = candidates[0]
            return position, rotation, angle
        reference = self._initial_grasp_rotation()
        if reference is None:
            reference = self.motion.data.site("grasp_site").xmat.reshape(3, 3)
        angle, position, rotation = min(
            candidates, key=lambda c: Rotation.from_matrix(reference.T @ c[2]).magnitude()
        )
        return position, rotation, angle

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
        if self.stage == "LOCALIZING":
            return "object", True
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
        w = self.motion
        w.update(state)
        elapsed = state.time - self.start
        cfg = self.cfg
        try:
            if self.stage == "LOCALIZING":
                self._tick_localizing(elapsed)
                return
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
        self.motion.move(position, rotation=self.grasp_rotation, orientation_site=True)

    def _ramp_move_saved(self, start, end, elapsed, duration):
        """Publish a linear Cartesian ramp."""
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
        if self.stage == "INITIAL":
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
        return self.motion.action()

    def result_details(self, state):
        """Report grasp-specific metrics without coupling the runner to this task."""
        return {
            "initial_object_position": self.initial_object_position.tolist(),
            "object_position": state.object_position.tolist(),
            "lift_height_m": float(state.object_position[2] - self.initial_object_z),
            "grasp_pose": str(self.pose_path) if self.pose_path else None,
            "object_z_symmetry_degrees": self.symmetry_angle if self.localization_applied else None,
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

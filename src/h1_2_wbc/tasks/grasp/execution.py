"""Execute the saved grasp stages and verify contact and lift."""

from datetime import datetime
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from h1_2_wbc.tasks.state import hand_object_contacts
from h1_2_wbc.planning.grasp.geometry import above_object_target


def _log_pregrasp(message):
    try:
        path = Path.home() / ".ros/log/pregrasp.log"
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("a", encoding="utf-8") as stream:
            stream.write(f"{datetime.now().isoformat(timespec='milliseconds')} {message}\n")
    except OSError as exc:
        if not getattr(_log_pregrasp, "warned", False):
            print(f"[预抓取] 日志写入失败 {exc}", flush=True)
            _log_pregrasp.warned = True


class GraspExecutionMixin:
    def begin_finish(self, state):
        """Operator-requested release, observation waypoint, then arm lowering."""
        if not self.cfg.get('vision_observation_arm') or not self.cfg.get('finish_return_arm'):
            raise RuntimeError('Finish sequence requires observation and return joint poses')
        self.state = state
        self.motion.hold_current()
        self.motion.reset_grasp_hold()
        self.finished = self.success = False
        self.reason = ''
        self.motion.set_hand_targets({self.motion.names[i]: float(
            self.motion.model.jnt_range[self.motion.jids[i], 0]) for i in self.motion.hand})
        self.transition('FINISH_OPEN')

    def _tick_finish(self, elapsed):
        w, cfg = self.motion, self.cfg
        if self.stage == 'FINISH_OPEN':
            if elapsed >= cfg.finish_open_seconds:
                w.move_arm_joints(cfg.vision_observation_arm)
                self.transition('FINISH_OBSERVE')
            return
        positions = cfg.vision_observation_arm if self.stage == 'FINISH_OBSERVE' else cfg.finish_return_arm
        indices = np.array([w.names.index(name) for name in positions])
        goal = np.array(list(positions.values()), dtype=float)
        error = np.max(np.abs(w.data.qpos[w.qadr[indices]] - goal))
        speed = np.max(np.abs(w.data.qvel[w.model.jnt_dofadr[w.jids[indices]]]))
        if ((not getattr(cfg, 'motion_feedback_checks_enabled', True) and self._command_motion_ready())
                or (getattr(cfg, 'motion_feedback_checks_enabled', True)
                    and error <= np.deg2rad(cfg.joint_tolerance_deg)
                    and speed <= np.deg2rad(cfg.speed_tolerance_deg_s))):
            if self.stage == 'FINISH_OBSERVE':
                w.move_arm_joints(cfg.finish_return_arm)
                self.transition('FINISH_LOWER')
            else:
                self.finished = True
                self.transition('FINISH_DONE')
        elif elapsed > cfg.motion_timeout:
            self.fail(f'{self.stage}: finish arm waypoint did not converge')

    def _configure_saved_geometry(self):
        """Derive the saved-pose grasp geometry. Pure geometry, no control."""
        selected = getattr(self, 'selected_above_object', None)
        self.above_object = np.asarray(selected).copy() if selected is not None else above_object_target(
            getattr(self, 'pregrasp_reference_position', self.grasp), self.planning_object_quaternion,
            self.planning_object_position,
            clearance=self.cfg.safe_transit_clearance,
            retreat=float(self.cfg.get('above_object_x_retreat_m', 0.0)))
        # SAFE_LIFT previously retargeted the very same point as
        # above_object, so the arm settled twice during one transit and the
        # second wait cost 10-20 s. The elbow-open hold already establishes
        # the clear transit posture, so the arm now goes straight there.
        self.safe_lift = self.above_object.copy()
        self.test_lift = self.grasp + np.array([0.0, 0.0, self.cfg.test_lift_height])
        self.lift = self.grasp + np.array([0.0, 0.0, self.cfg.lift_height])
        self.localization_applied = True

    def _move_saved(self, position, *, test_lift_motion=False, pregrasp_motion=False, rotation=None):
        if (test_lift_motion
                and getattr(self, "test_lift_start_position", None) is not None):
            # The closed-hand measured pose supersedes any preflight lift endpoint.
            self.motion.move(position, rotation=self.test_lift_rotation, orientation_site=True,
                             ik_stage="test_lift")
            return
        reference = None
        if self.saved_arm_plan is not None and self.motion.ik_method in ("solve_then_interpolate", "foot_cartesian"):
            endpoints, metrics = self.saved_arm_plan
            targets = (self.above_object, self.grasp, self.test_lift, self.lift)
            for endpoint, target, label in zip(endpoints, targets, ("above", "close", "test_lift", "lift")):
                if np.array_equal(position, target) and pregrasp_motion == (label == 'above'):
                    reference = endpoint
                    if self.grasp_ik_backend == "curobo":
                        if not self.curobo_paths_executed or self.curobo_paths_executed[-1]["target"] != label:
                            self.curobo_paths_executed.append({"target": label, **metrics})
                    break
        stage = "approach" if pregrasp_motion else "grasp"
        if rotation is None:
            rotation = getattr(self, 'pregrasp_rotation', self.grasp_rotation) if pregrasp_motion else self.grasp_rotation
        self.motion.move(position, rotation=rotation, orientation_site=True,
                         posture_reference=reference, ik_stage=stage)

    def _ramp_move_saved(self, start, end, elapsed, duration, *, test_lift_motion=False):
        """Let the motion layer interpolate, or ramp legacy incremental targets."""
        if self.motion.ik_method in ("solve_then_interpolate", "cartesian_interpolate", "foot_cartesian"):
            # Keep a stable end goal: TaskMotion owns the joint or Cartesian path.
            self._move_saved(end, test_lift_motion=test_lift_motion)
            return
        phase = np.clip(elapsed / duration, 0.0, 1.0)
        rotation = None
        if not test_lift_motion and start is self.above_object and end is self.grasp:
            rotation = Slerp([0., 1.], Rotation.from_matrix([
                getattr(self, 'pregrasp_rotation', self.grasp_rotation), self.grasp_rotation]))(phase).as_matrix()
        self._move_saved(start + phase * (end - start), test_lift_motion=test_lift_motion, rotation=rotation)

    def _linear_close_saved_hand(self, elapsed):
        """Use the configured finger transition while keeping the close-stage dwell."""
        phase = (np.clip(elapsed / self.cfg.close_seconds, 0.0, 1.0)
                 if self.cfg.get('hand_interpolation_enabled', True) else 1.0)
        blend = phase
        opened = self.approach_fingers
        closed = self.closed_fingers
        targets = {
            name: float(opened.get(name, 0.0) + blend * (closed.get(name, 0.0) - opened.get(name, 0.0)))
            for name in set(opened) | set(closed)
        }
        self.motion.set_hand_targets(targets)

    def _command_motion_ready(self):
        """Command interpolation completion; no measured arrival/speed checks."""
        w = self.motion
        if w.ik_method == 'foot_cartesian' and getattr(w, 'arm_goal', None) is not None:
            return (w._cartesian_segment is not None and w._cartesian_phase >= 1. - 1e-12
                    and getattr(w, '_foot_cartesian_final_target_ready', False))
        # The deployment sender can lag the worker's interpolated target. Wait
        # for the rate-limited outgoing command, without checking measured arrival.
        sent = getattr(w, 'commanded_robot_positions', None)
        if sent is not None:
            indices = (w.ik_joints if getattr(w, 'arm_goal', None) is not None
                       else (getattr(w, 'arm_joint_goal', None) or {}).keys())
            limits = getattr(w, 'robot_command_limits', {})
            for index in indices:
                name = w.names[index]
                expected = float(w.target[index])
                if name in limits:
                    expected = float(np.clip(expected, *limits[name]))
                if name not in sent or abs(sent[name] - expected) > 1e-6:
                    return False
        if getattr(w, 'arm_goal', None) is not None:
            if w.ik_method in ('cartesian_interpolate', 'foot_cartesian'):
                return w._cartesian_segment is not None and w._cartesian_phase >= 1. - 1e-12
            if w.ik_method == 'solve_then_interpolate':
                return (w.arm_solution is not None
                        and np.allclose(w.target[w.ik_joints], w.arm_solution, atol=1e-8, rtol=0.))
        goals = getattr(w, 'arm_joint_goal', None)
        return not goals or all(abs(w.target[index] - goal) < 1e-8 for index, goal in goals.items())

    def _motion_ready(self, target, position_tolerance=None, orientation_tolerance_deg=None, *, rotation=None):
        w, cfg = self.motion, self.cfg
        if not getattr(cfg, 'motion_feedback_checks_enabled', True):
            return self._command_motion_ready()
        if (w.ik_method in ("cartesian_interpolate", "foot_cartesian") and w.arm_goal is not None
                and (w._cartesian_segment is None or w._cartesian_phase < 1. - 1e-12)):
            return False
        tolerance = cfg.position_tolerance if position_tolerance is None else position_tolerance
        angle = cfg.orientation_tolerance_deg if orientation_tolerance_deg is None else orientation_tolerance_deg
        site_error = float(np.linalg.norm(w.data.site("grasp_site").xpos - target))
        site_rotation = w.data.site("grasp_site").xmat.reshape(3, 3)
        goal_rotation = self.grasp_rotation if rotation is None else rotation
        orientation_error = Rotation.from_matrix(goal_rotation @ site_rotation.T).magnitude()
        measured = w.data.qpos[w.qadr[w.ik_joints]]
        joint_error = float(np.max(np.abs(measured - w.target[w.ik_joints])))
        dof = w.model.jnt_dofadr[w.jids[w.ik_joints]]
        speed = float(np.max(np.abs(w.data.qvel[dof])))
        return (
            site_error <= tolerance
            and orientation_error <= np.deg2rad(angle)
            and joint_error <= np.deg2rad(cfg.joint_tolerance_deg)
            and speed <= np.deg2rad(cfg.speed_tolerance_deg_s)
        )

    def _print_above_object_diagnostics(self, elapsed, *, status="waiting"):
        """Report measured FK/feedback without changing the readiness decision."""
        last = getattr(self, "_above_object_last_log_elapsed", float('-inf'))
        if status == "waiting" and 0 <= elapsed - last < 2.0:
            return
        self._above_object_last_log_elapsed = elapsed
        w, cfg = self.motion, self.cfg
        site = w.data.site("grasp_site")
        delta = site.xpos - self.above_object
        position_error = float(np.linalg.norm(delta))
        actual_rotation = Rotation.from_matrix(site.xmat.reshape(3, 3))
        target_rotation = Rotation.from_matrix(getattr(self, 'pregrasp_rotation', self.grasp_rotation))
        rotation_error = actual_rotation * target_rotation.inv()
        orientation_error = float(rotation_error.magnitude())
        _log_pregrasp('[pregrasp tracking] frame=task, quaternion=wxyz, error=actual-target; '
              f'actual_xyz_m={np.array2string(site.xpos, precision=6)} '
              f'actual_quat={np.array2string(actual_rotation.as_quat()[[3, 0, 1, 2]], precision=6)}; '
              f'target_xyz_m={np.array2string(self.above_object, precision=6)} '
              f'target_quat={np.array2string(target_rotation.as_quat()[[3, 0, 1, 2]], precision=6)}; '
              f'position_error_xyz_m={np.array2string(delta, precision=6)} '
              f'position_error_m={position_error:.6f} '
              f'rotation_error_rotvec_task_rad={np.array2string(rotation_error.as_rotvec(), precision=6)} '
              f'rotation_error_deg={np.degrees(orientation_error):.3f}')
        ik_summary = '无数据'
        diagnostic = getattr(w, 'pregrasp_ik_diagnostic', None)
        if (getattr(w, 'ik_method', None) == 'foot_cartesian' and diagnostic is not None
                and diagnostic['segment'] is getattr(w, '_cartesian_segment', None)
                and np.array_equal(diagnostic['goal_position'], self.above_object)
                and np.array_equal(diagnostic['goal_rotation'], getattr(self, 'pregrasp_rotation', self.grasp_rotation))):
            ik_position = diagnostic['position']
            ik_rotation = Rotation.from_matrix(diagnostic['rotation'])
            ik_delta = ik_position - self.above_object
            ik_rotation_error = ik_rotation * target_rotation.inv()
            ik_summary = f"{np.linalg.norm(ik_delta)*1000:.1f} mm / {np.degrees(ik_rotation_error.magnitude()):.1f}°"
            _log_pregrasp('[pregrasp IK solution] '
                  f'position_error_m={np.linalg.norm(ik_delta):.6f} '
                  f'rotation_error_deg={np.degrees(ik_rotation_error.magnitude()):.3f}')
        indices = w.ik_joints
        measured, target = w.data.qpos[w.qadr[indices]], w.target[indices]
        errors = np.abs(measured - target)
        velocities = w.data.qvel[w.model.jnt_dofadr[w.jids[indices]]]
        joint_index, speed_index = int(np.argmax(errors)), int(np.argmax(np.abs(velocities)))
        joint_error, speed = float(errors[joint_index]), float(abs(velocities[speed_index]))
        checks = {
            "position": position_error <= cfg.position_tolerance,
            "orientation": orientation_error <= np.deg2rad(cfg.orientation_tolerance_deg),
            "joint": joint_error <= np.deg2rad(cfg.joint_tolerance_deg),
            "speed": speed <= np.deg2rad(cfg.speed_tolerance_deg_s),
        }
        blocked = ','.join(name for name, passed in checks.items() if not passed) or 'none'
        if not getattr(cfg, 'motion_feedback_checks_enabled', True):
            blocked = 'feedback_checks_disabled'
        _log_pregrasp(
            f"[ABOVE_OBJECT diagnostics] status={status}, elapsed={elapsed:.2f}s, blocked={blocked}\n"
            f"  position_error={position_error * 1000:.2f} mm "
            f"(limit={cfg.position_tolerance * 1000:.2f} mm), "
            f"actual_xyz={np.array2string(site.xpos, precision=5)}, "
            f"target_xyz={np.array2string(self.above_object, precision=5)}, "
            f"delta_xyz_mm={np.array2string(delta * 1000, precision=2)}\n"
            f"  orientation_error={np.degrees(orientation_error):.2f} deg "
            f"(limit={cfg.orientation_tolerance_deg:.2f} deg)\n"
            f"  max_joint_error={np.degrees(joint_error):.2f} deg "
            f"(limit={cfg.joint_tolerance_deg:.2f} deg), joint={w.names[indices[joint_index]]}, "
            f"measured={np.degrees(measured[joint_index]):.2f} deg, "
            f"target={np.degrees(target[joint_index]):.2f} deg\n"
            f"  max_joint_speed={np.degrees(speed):.2f} deg/s "
            f"(limit={cfg.speed_tolerance_deg_s:.2f} deg/s), "
            f"joint={w.names[indices[speed_index]]}, "
            f"signed_speed={np.degrees(velocities[speed_index]):.2f} deg/s",
        )
        if status != "waiting":
            print(f"\033[34mIK误差 {ik_summary}，实际误差 {position_error*1000:.1f} mm / "
                  f"{np.degrees(orientation_error):.1f}°\033[0m", flush=True)
            _log_pregrasp(
                "[pregrasp joint tracking] degrees; error=measured-target\n"
                + "\n".join(
                    f"  {w.names[index]}: measured={np.degrees(actual):.2f}, "
                    f"target={np.degrees(goal):.2f}, error={np.degrees(actual - goal):+.2f}"
                    for index, actual, goal in zip(indices, measured, target)
                ),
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
        if not getattr(self, 'compact_log', False):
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
        if not self.state.contact_feedback_available:
            return False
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
        new_preload = min(self.grip_preload + cfg.grip_recovery_step_rad, cfg.max_grip_preload_rad)
        if new_preload <= self.grip_preload:
            return
        self.grip_preload = new_preload
        self.last_grip_recovery = self.state.time
        self.motion.hold_grasp_from_current(
            self.approach_fingers,
            self.closed_fingers,
            self.grip_preload,
        )
        if not getattr(self, 'compact_log', False):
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
                (not getattr(cfg, 'motion_feedback_checks_enabled', True) and self._command_motion_ready())
                or (getattr(cfg, 'motion_feedback_checks_enabled', True)
                    and joint_error <= np.deg2rad(cfg.joint_tolerance_deg)
                    and speed <= np.deg2rad(cfg.speed_tolerance_deg_s))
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
            ready = (self._command_motion_ready() if not getattr(cfg, 'motion_feedback_checks_enabled', True)
                     else angle_error < np.deg2rad(cfg.joint_tolerance_deg)
                     and speed < np.deg2rad(cfg.speed_tolerance_deg_s))
            if elapsed > cfg.elbow_open_seconds and ready:
                self._move_saved(self.safe_lift, pregrasp_motion=True)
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
                rotation=getattr(self, 'pregrasp_rotation', self.grasp_rotation),
            ):
                self._move_saved(self.above_object, pregrasp_motion=True)
                self.transition("ABOVE_OBJECT")
            elif elapsed > cfg.motion_timeout:
                site = w.data.site("grasp_site")
                pos_error = np.linalg.norm(site.xpos - self.safe_lift)
                rot_error = Rotation.from_matrix(getattr(self, 'pregrasp_rotation', self.grasp_rotation)
                                                @ site.xmat.reshape(3, 3).T).magnitude()
                self.fail(f"Safe lift pose did not converge: {pos_error:.3f} m, {np.degrees(rot_error):.1f} deg")
        elif self.stage == "ABOVE_OBJECT":
            ready = self._motion_ready(
                self.above_object, rotation=getattr(self, 'pregrasp_rotation', self.grasp_rotation))
            if w.ik_method == 'foot_cartesian' and not ready:
                self.pregrasp_dwell_started = None
            dwell = cfg.get('pregrasp_dwell_seconds', 0.0)
            if ready and dwell > 0.0:
                if self.pregrasp_dwell_started is None:
                    self.pregrasp_dwell_started = self.state.time
                    _log_pregrasp(f'[pregrasp] motion command complete; holding {dwell:.1f}s before DESCEND')
                if self.state.time - self.pregrasp_dwell_started < dwell:
                    self._print_above_object_diagnostics(elapsed)
                    return
            if elapsed > cfg.above_object_seconds and ready:
                self._print_above_object_diagnostics(elapsed, status="ready")
                if w.ik_method in ("solve_then_interpolate", "cartesian_interpolate", "foot_cartesian"):
                    self._move_saved(self.grasp)
                self.transition("DESCEND")
            elif elapsed > cfg.motion_timeout:
                self._print_above_object_diagnostics(elapsed, status="timeout")
                self.fail("Above-object pose did not converge")
            else:
                self._print_above_object_diagnostics(elapsed)
        elif self.stage == "DESCEND":
            if w.ik_method == "incremental":
                self._ramp_move_saved(self.above_object, self.grasp, elapsed, cfg.descent_seconds)
            position_error = float(np.linalg.norm(w.data.site("grasp_site").xpos - self.grasp))
            if w.ik_method == 'foot_cartesian':
                if not self._command_motion_ready():
                    self.grasp_dwell_started = None
                    return
                if self.grasp_dwell_started is None:
                    self.grasp_dwell_started = self.state.time
                    if not getattr(self, 'compact_log', False):
                        print(f'[grasp] final Cartesian target reached; solving for '
                              f'{cfg.get("pregrasp_dwell_seconds", 0.0):.1f}s before CLOSE', flush=True)
                if self.state.time - self.grasp_dwell_started < cfg.get('pregrasp_dwell_seconds', 0.0):
                    return
            if (getattr(getattr(self, 'saved_pose', None), 'pregrasp_position_in_object', None) is not None
                    and ((w.ik_method == 'incremental' and elapsed < cfg.descent_seconds)
                         or not self._command_motion_ready())):
                return  # A taught pair must finish the grasp motion before closing.
            if (position_error <= cfg.descent_close_position_tolerance
                    or elapsed >= cfg.descent_close_timeout):
                reason = 'position_ready' if position_error <= cfg.descent_close_position_tolerance else 'timeout'
                if reason == 'timeout' or not getattr(self, 'compact_log', False):
                    print(f'[接近物体 → 闭合手指] 原因={"位置已到达" if reason == "position_ready" else "等待超时"}，耗时={elapsed:.2f} 秒， '
                          f'位置误差={position_error * 1000:.2f} 毫米', flush=True)
                self.contact_frames = 0
                self.transition("CLOSE")

    def _tick_grip(self, elapsed):
        cfg, w, state = self.cfg, self.motion, self.state
        if self.stage == "CLOSE":
            self._linear_close_saved_hand(elapsed)
            if self.verification_mode == "attempt_only":
                hand_error = np.max(np.abs(w.data.qpos[w.qadr[w.hand]] - w.target[w.hand]))
                if elapsed >= cfg.close_seconds and (
                        not getattr(cfg, 'hand_feedback_checks_enabled', True)
                        or hand_error <= np.deg2rad(cfg.joint_tolerance_deg)):
                    self.verification_status = "unverified"
                    self._begin_test_lift()
                    self.transition("TEST_LIFT")
                elif elapsed > cfg.close_timeout:
                    self.fail("Hand did not reach the attempted closing target")
                return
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
                self._begin_test_lift()
                self.transition("TEST_LIFT")
            elif elapsed > cfg.close_timeout:
                self._close_diagnostics()
                self._restart_vision_grasp("No stable opposing thumb/finger contacts after closing")

    def _begin_test_lift(self):
        """Freeze measured hand/object baselines at the end of each closure."""
        site = self.motion.data.site("grasp_site")
        self.test_lift_start_position = site.xpos.copy()
        self.test_lift_rotation = site.xmat.reshape(3, 3).copy()
        height = float(self.cfg.test_lift_height)
        tolerance = float(self.config.controller.ik.get("solve_test_lift_position_tolerance", 0.002))
        if not all(np.isfinite(v) and v > 0 for v in (height, tolerance)):
            raise ValueError("Test-lift height and position tolerance must be finite and positive")
        self.test_lift = self.test_lift_start_position + np.array([0., 0., height])
        self.test_lift_start_object_z = (None if self.state.object_position is None
                                         else float(self.state.object_position[2]))
        self.active_test_lift_diagnostic = {
            "attempt": len(self.test_lift_diagnostics) + 1,
            "started_time_s": float(self.state.time),
            "hand_start_position_m": self.test_lift_start_position.tolist(),
            "object_start_z_m": self.test_lift_start_object_z,
            "target_position_m": self.test_lift.tolist(),
            "requested_hand_rise_m": height,
            "position_tolerance_m": tolerance,
            "status": "running",
        }
        self.test_lift_diagnostics.append(self.active_test_lift_diagnostic)
        self._update_test_lift_diagnostics()

    def _update_test_lift_diagnostics(self):
        site_position = self.motion.data.site("grasp_site").xpos
        object_z = None if self.state.object_position is None else float(self.state.object_position[2])
        object_rise = (None if object_z is None or self.test_lift_start_object_z is None
                       else object_z - self.test_lift_start_object_z)
        error = float(np.linalg.norm(site_position - self.test_lift))
        row = self.active_test_lift_diagnostic
        row.update({
            "time_s": float(self.state.time),
            "hand_position_m": site_position.tolist(),
            "hand_rise_m": float(site_position[2] - self.test_lift_start_position[2]),
            "hand_target_error_m": error,
            "object_z_m": object_z,
            "object_rise_since_close_m": object_rise,
            # Retain the historical episode-origin metric for result consumers.
            "object_rise_m": (None if object_z is None or self.initial_object_z is None
                               else object_z - self.initial_object_z),
            "height_ok": bool(object_rise is not None and object_rise >= self.cfg.min_test_lift),
        })
        return row

    def _report_test_lift(self, status):
        row = self.active_test_lift_diagnostic
        row["status"] = status
        object_rise = row["object_rise_since_close_m"]
        object_text = "unavailable" if object_rise is None else f"{object_rise * 1000:.2f} mm"
        if not getattr(self, 'compact_log', False):
            print(f"test lift {status}: hand_rise={row['hand_rise_m'] * 1000:.2f} mm, "
                  f"object_rise={object_text}, hand_error={row['hand_target_error_m'] * 1000:.2f} mm",
                  flush=True)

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
            self._ramp_move_saved(self.test_lift_start_position, self.test_lift, elapsed,
                                  cfg.test_lift_seconds, test_lift_motion=True)
            diagnostic = self._update_test_lift_diagnostics()
            if self.verification_mode == "attempt_only":
                if elapsed >= cfg.test_lift_seconds and self._motion_ready(
                    self.test_lift, rotation=self.test_lift_rotation,
                ):
                    self._report_test_lift("unverified")
                    self.transition("LIFT")
                elif elapsed > cfg.motion_timeout:
                    self._report_test_lift("failed")
                    self.fail("Attempted test-lift motion did not converge")
                return
            height_ok = diagnostic["height_ok"]
            stable_contacts = self._stable_grasp_contacts()
            stable = height_ok and stable_contacts
            self.test_lift_frames = self.test_lift_frames + 1 if stable else 0
            required = max(1, round(cfg.test_lift_confirm_seconds * self.config.simulation.control_hz))
            diagnostic.update(opposing_contacts_stable_now=bool(stable_contacts),
                              consecutive_loaded_frames=self.test_lift_frames, required_loaded_frames=required)
            if elapsed >= cfg.test_lift_seconds and self.test_lift_frames >= required:
                self._report_test_lift("passed")
                self.transition("LIFT")
            elif elapsed >= cfg.test_lift_seconds + cfg.test_lift_retry_delay_seconds:
                self._report_test_lift("failed")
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
            elif elapsed >= cfg.test_lift_seconds and not (height_ok and stable_contacts):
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
            if self.verification_mode == "attempt_only":
                if elapsed >= cfg.lift_seconds and self._motion_ready(self.lift):
                    self.motion.hold_arm_current()
                    self.verification_status = "unverified"
                    self.transition("HOLD_UNVERIFIED")
                elif elapsed > cfg.motion_timeout:
                    self.fail("Attempted lift motion did not converge")
                return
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
                self.verification_status = "verified"
                self.transition("DONE")
            elif elapsed > cfg.hold_timeout:
                self.fail("Could not sustain the configured lift and opposing contacts")
        elif self.stage == "DONE":
            lift = state.object_position[2] - self.initial_object_z
            if lift < cfg.maintenance_lift or not self._stable_grasp_contacts():
                self._recover_grip()

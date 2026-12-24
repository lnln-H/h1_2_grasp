"""Task-side inverse kinematics and joint-position command generation."""

import mujoco
import numpy as np
from h1_2_wbc.kinematics.ik import ArmIK

from h1_2_wbc.joints import actuator_groups
from h1_2_wbc.planning.cartesian import CartesianSegment


class TaskMotion:
    def __init__(self, model, metadata, settings):
        self.model, self.config = model, metadata
        self.data = mujoco.MjData(model)
        self.settings = settings.controller
        self.task_settings = settings.task
        backend = str(self.settings.ik.get("backend", "jacobian"))
        if backend == "upper_body":
            native_values = (self.settings.ik.interpolation_max_step,
                             self.settings.ik.solve_step_orientation_weight,
                             self.settings.ik.solve_endpoint_position_tolerance,
                             self.settings.ik.solve_endpoint_orientation_tolerance)
            if (not all(np.isfinite(value) and value > 0 for value in native_values)
                    or int(self.settings.ik.solve_max_iterations) <= 0):
                raise ValueError("UpperBodyIK solver or execution rate settings are invalid")
        else:
            if (not np.isfinite(self.settings.ik.elbow_clearance) or self.settings.ik.elbow_clearance < 0
                    or not np.isfinite(self.settings.ik.elbow_clearance_weight)
                    or self.settings.ik.elbow_clearance_weight < 0):
                raise ValueError("IK elbow clearance and its weight must be finite and non-negative")
            if (
                not np.isfinite(self.settings.ik.interpolation_max_step)
                or self.settings.ik.interpolation_max_step <= 0
                or self.settings.ik.interpolation_max_step > self.settings.ik.max_step
                or not np.isfinite(self.settings.ik.solve_step_orientation_weight)
                or self.settings.ik.solve_step_orientation_weight <= 0
                or int(self.settings.ik.solve_max_iterations) <= 0
                or not np.isfinite(self.settings.ik.solve_stall_tolerance)
                or self.settings.ik.solve_stall_tolerance < 0
                or not np.isfinite(self.settings.ik.solve_endpoint_position_tolerance)
                or self.settings.ik.solve_endpoint_position_tolerance <= 0
                or not np.isfinite(self.settings.ik.solve_endpoint_orientation_tolerance)
                or self.settings.ik.solve_endpoint_orientation_tolerance <= 0
                or not np.isfinite(self.settings.ik.elbow_outward_target)
                or self.settings.ik.elbow_outward_target <= 0
                or not np.isfinite(self.settings.ik.min_elbow_outward_offset)
                or self.settings.ik.min_elbow_outward_offset < 0
                or self.settings.ik.min_elbow_outward_offset > self.settings.ik.elbow_outward_target
                or not np.isfinite(self.settings.ik.elbow_outward_weight)
                or self.settings.ik.elbow_outward_weight < 0
            ):
                raise ValueError("One-shot IK interpolation, posture, or path settings are invalid")
        self.grasp_rotation = np.array(self.settings.grasp_rotation)
        self.wall_rotation = np.array(self.settings.wall_rotation)
        self.names = [a["joint"] for a in self.config["actuators"]]
        self.jids = np.array([self.model.joint(n).id for n in self.names])
        self.qadr = self.model.jnt_qposadr[self.jids]
        self.side = self.task_settings.get("grasp_side", "right")
        other = "left" if self.side == "right" else "right"
        self.arm = np.array(
            [
                i
                for i, n in enumerate(self.names)
                if n.startswith(self.side + "_") and ("shoulder" in n or "elbow" in n or "wrist" in n)
            ]
        )
        self.arms = set(self.arm) | {self.names.index(self.names[i].replace(self.side + "_", other + "_", 1)) for i in self.arm}
        self.ik_joints = self.arm.copy()
        if backend == "upper_body" and self.settings.ik.get("allow_waist", False):
            self.ik_joints = np.r_[self.names.index("torso_joint"), self.arm]
        self.robot, self.all_hand = actuator_groups(self.names)
        self.hand = np.array([i for i in self.all_hand if self.names[i].startswith(self.side + "_")], dtype=int)
        self.target = np.zeros(len(self.names))
        self._grasp_hold_origin = None
        self.arm_goal = None
        self.arm_posture_reference = None
        self.arm_joint_goal = None
        self.arm_solution = None
        self._cartesian_segment = None
        self._clearance_route = None
        self._clearance_route_index = 0
        if backend == "upper_body":
            from h1_2_wbc.kinematics.upper_body_arm import UpperBodyArmIK
            ik_class = UpperBodyArmIK
        elif backend == "jacobian":
            ik_class = ArmIK
        else:
            raise ValueError(f"Unknown controller.ik.backend: {backend}")
        self.ik = ik_class(self.model, self.jids[self.ik_joints], self.settings.ik)
        self.ik_method = str(self.settings.ik.method)
        if self.ik_method not in ("incremental", "solve_then_interpolate", "cartesian_interpolate", "foot_cartesian"):
            raise ValueError(
                "controller.ik.method must be incremental, solve_then_interpolate, cartesian_interpolate or foot_cartesian"
            )
        if self.ik_method in ("cartesian_interpolate", "foot_cartesian"):
            if backend != "upper_body":
                raise ValueError("cartesian_interpolate currently requires the upper_body IK backend")
            values = (settings.simulation.control_hz, self.settings.ik.cartesian_linear_speed,
                      self.settings.ik.cartesian_angular_speed,
                      self.settings.ik.cartesian_position_tolerance,
                      self.settings.ik.cartesian_orientation_tolerance)
            if not all(np.isfinite(v) and v > 0 for v in values):
                raise ValueError("Cartesian speeds, frequency and tolerances must be finite and positive")
            self._cartesian_hz = float(settings.simulation.control_hz)
            self._cartesian_data = mujoco.MjData(model)

    def update(self, state):
        """Update the controller's private kinematics from a detached observation."""
        self.data.qpos[:] = state.qpos
        self.data.qvel[:] = state.qvel
        self.data.time = state.time
        mujoco.mj_forward(self.model, self.data)

    def reset(self, state):
        """Compute initial robot posture; the caller chooses whether to apply it."""
        if hasattr(self.ik, "solve_history"):
            self.ik.solve_calls = 0
            self.ik.solve_history.clear()
        self.update(state)
        measured = self.data.qpos[self.qadr].copy()
        self.target[:] = measured
        for name, value in self.settings.initial_arm.items():
            index = self.names.index(name)
            self.target[index] = float(np.clip(value, *self.model.jnt_range[self.jids[index]]))
        self._grasp_hold_origin = None
        self.set_hand(0)
        self.arm_goal = None
        self.arm_posture_reference = None
        self.arm_joint_goal = None
        self.arm_solution = None
        self._cartesian_segment = None
        self._clearance_route = None
        return self.target.copy()

    def hold_current(self):
        """Use the measured posture as target without changing simulator state."""
        self.target[:] = self.data.qpos[self.qadr]
        self.arm_goal = None
        self.arm_posture_reference = None
        self.arm_joint_goal = None
        self.arm_solution = None
        self._cartesian_segment = None
        self._clearance_route = None

    def hold_arm_current(self):
        """Freeze only the arm at its measured posture, preserving hand targets."""
        self.target[self.ik_joints] = self.data.qpos[self.qadr[self.ik_joints]]
        self.arm_goal = None
        self.arm_posture_reference = None
        self.arm_joint_goal = None
        self.arm_solution = None
        self._cartesian_segment = None
        self._clearance_route = None

    def set_clearance_route(self, path):
        """Install a checked joint detour; hand goals and Cartesian goal stay intact."""
        path = np.asarray(path, dtype=float)
        if path.ndim != 2 or path.shape[0] < 2 or path.shape[1] != len(self.ik_joints):
            raise ValueError("Clearance route must contain at least two IK-joint waypoints")
        for waypoint in path:
            self.ik._validate_interpolation_path(self.data.qpos, waypoint)
        self._clearance_route = path.copy()
        self._clearance_route_index = 1
        # The rejected nominal increment must never survive installation.
        self.target[self.ik_joints] = self.data.qpos[self.qadr[self.ik_joints]]

    def _clearance_route_action(self):
        index = self._clearance_route_index
        waypoint = self._clearance_route[index]
        measured = self.data.qpos[self.qadr[self.ik_joints]]
        step = float(self.settings.ik.interpolation_max_step)
        if (index < len(self._clearance_route) - 1
                and np.max(np.abs(self.target[self.ik_joints] - waypoint)) < 1e-10
                and np.max(np.abs(measured - waypoint)) <= step):
            index += 1
            self._clearance_route_index = index
            waypoint = self._clearance_route[index]
        self.target[self.ik_joints] = self.ik.interpolate(
            self.data.qpos, waypoint, self.target[self.ik_joints])

    def action(self):
        """Publish joint targets in the environment's named joint order."""
        if getattr(self, '_clearance_route', None) is not None:
            self._clearance_route_action()
        elif self.arm_goal is not None:
            position, rotation, site_name, orientation_site = self.arm_goal
            ik_kwargs = ({"tolerance_stage": getattr(self, "arm_ik_stage", None)}
                         if getattr(self.ik, "native_constraints_only", False) else {})
            if self.ik_method == "foot_cartesian":
                from h1_2_wbc.planning.foot_cartesian import track_foot_cartesian
                track_foot_cartesian(self, position, rotation, site_name, orientation_site)
            elif self.ik_method == "cartesian_interpolate":
                self._cartesian_action(position, rotation, site_name, orientation_site)
            elif self.ik_method == "incremental":
                self.target[self.ik_joints] = self.ik.step(
                    self.data.qpos, position, rotation, site_name, orientation_site,
                    posture_reference=self.arm_posture_reference,
                    **ik_kwargs,
                )
            else:
                if self.arm_solution is None:
                    if self.arm_posture_reference is None:
                        self.arm_solution = self.ik.solve(
                            self.data.qpos, position, rotation, site_name, orientation_site, **ik_kwargs
                        )
                    else:
                        self.ik._validate_interpolation_path(self.data.qpos, self.arm_posture_reference)
                        self.arm_solution = self.arm_posture_reference.copy()
                self.target[self.ik_joints] = self.ik.interpolate(
                    self.data.qpos,
                    self.arm_solution,
                    self.target[self.ik_joints],
                )
        elif self.arm_joint_goal is not None:
            if not getattr(self.task_settings, 'motion_feedback_checks_enabled', True):
                # A command segment takes physical time even without arrival checks.
                start_time, duration, starts = self._joint_command_segment
                phase = np.clip((self.data.time - start_time) / duration, 0., 1.)
                for index, goal in self.arm_joint_goal.items():
                    self.target[index] = starts[index] + phase * (goal - starts[index])
            else:
                for index, goal in self.arm_joint_goal.items():
                    current = self.data.qpos[self.qadr[index]]
                    self.target[index] = current + np.clip(goal - current, -self.settings.ik.max_step, self.settings.ik.max_step)
        return {
            "joint_position": self.target[self.robot].copy(),
            "hand_position": self.target[self.all_hand].copy(),
        }

    def _cartesian_action(self, position, rotation, site_name, orientation_site):
        """Solve successive Cartesian poses; never blend endpoint joint angles.

        Backtrack in task space when a step would exceed the joint command limit.
        A failed waypoint leaves the previous command and phase intact.
        """
        seed = self.data.qpos.copy()
        seed[self.ik.qadr] = self.target[self.ik_joints]
        if self._cartesian_segment is None:
            data = self._cartesian_data
            data.qpos[:] = seed
            mujoco.mj_forward(self.model, data)
            start_rotation = (data.site(site_name).xmat.reshape(3, 3) if orientation_site
                              else data.xmat[self.ik.hand_body].reshape(3, 3))
            self._cartesian_segment = CartesianSegment(
                data.site(site_name).xpos, start_rotation, position, rotation)
            self._cartesian_phase = 0.
        segment = self._cartesian_segment
        step = segment.phase_step(self.settings.ik.cartesian_linear_speed / self._cartesian_hz,
                                  self.settings.ik.cartesian_angular_speed / self._cartesian_hz)
        step = min(step, 1. - self._cartesian_phase)
        failure = "joint increment exceeds interpolation_max_step"
        for _ in range(12):
            phase = self._cartesian_phase + step
            waypoint, orientation = segment.pose(phase)
            try:
                solution = self.ik.solve_cartesian(seed, waypoint, orientation, site_name, orientation_site)
                if np.max(np.abs(solution - self.target[self.ik_joints])) <= self.settings.ik.interpolation_max_step + 1e-12:
                    self.target[self.ik_joints] = solution
                    self._cartesian_phase = phase
                    return
            except RuntimeError as error:
                failure = str(error)
            step *= .5
        raise RuntimeError(f"Cartesian waypoint cannot be followed: {failure}")

    def elbow_clearance(self, data):
        return self.ik.elbow_clearance(data)

    def elbow_outward_offset(self, data):
        return self.ik.elbow_outward_offset(data)

    def move(self, position, site_name="grasp_site", rotation=None, orientation_site=False, *, posture_reference=None, ik_stage=None):
        """Set a Cartesian goal; each action computes one observed-state increment."""
        goal = (
            np.asarray(position, dtype=float).copy(),
            np.asarray(self.grasp_rotation if rotation is None else rotation, dtype=float).copy(),
            site_name,
            orientation_site,
        )
        changed = self.arm_goal is None or ik_stage != getattr(self, "arm_ik_stage", None) or not (
            goal[2:] == self.arm_goal[2:]
            and np.array_equal(goal[0], self.arm_goal[0])
            and np.array_equal(goal[1], self.arm_goal[1])
        )
        self.arm_joint_goal = None
        self.arm_goal = goal
        self.arm_ik_stage = ik_stage
        self.arm_posture_reference = posture_reference
        if changed:
            self.arm_solution = None
            self._cartesian_segment = None
            self._foot_cartesian_final_target_ready = False
            self._clearance_route = None

    def move_arm_joints(self, positions):
        """Move arms and an explicitly enabled IK waist from measured positions."""
        goals = {}
        for name, position in positions.items():
            index = self.names.index(name)
            if index not in self.arms and not (name == 'torso_joint' and index in self.ik_joints):
                raise ValueError(f"{name} is not an arm joint or enabled IK waist")
            goals[index] = float(np.clip(position, *self.model.jnt_range[self.jids[index]]))
        self.arm_goal = None
        self.arm_posture_reference = None
        self.arm_solution = None
        self.arm_joint_goal = goals
        starts = {index: float(self.data.qpos[self.qadr[index]]) for index in goals}
        speed = float(self.settings.joint_speed)
        if not np.isfinite(speed) or speed <= 0:
            raise ValueError('controller.joint_speed must be finite and positive')
        duration = max((abs(goals[index] - start) / speed for index, start in starts.items()), default=0.)
        self._joint_command_segment = (float(self.data.time), max(duration, 1e-9), starts)
        if not getattr(self.task_settings, 'motion_feedback_checks_enabled', True):
            for index, start in starts.items():
                self.target[index] = start
        self._cartesian_segment = None
        self._clearance_route = None

    def set_hand_targets(self, values, default=0.0):
        """Set the six active hand motors from a named saved pose."""
        for i in self.hand:
            self.target[i] = float(values.get(self.names[i], default))

    def hold_grasp_from_current(self, opened, closed, preload):
        """Hold established contacts with a small closing preload, not full squeeze."""
        if not np.isfinite(preload) or preload < 0:
            raise ValueError("Grasp preload must be finite and non-negative")
        if self._grasp_hold_origin is None:
            self._grasp_hold_origin = self.data.qpos[self.qadr[self.hand]].copy()
        for local_index, i in enumerate(self.hand):
            name = self.names[i]
            if "thumb_1_joint" in name:
                self.target[i] = np.clip(float(opened.get(name, self.target[i])), *self.model.jnt_range[self.jids[i]])
                continue
            current = float(self._grasp_hold_origin[local_index])
            direction = np.sign(float(closed.get(name, current)) - float(opened.get(name, current)))
            self.target[i] = np.clip(current + direction * preload, *self.model.jnt_range[self.jids[i]])

    def reset_grasp_hold(self):
        """Let the next loaded closure capture a fresh measured hand posture."""
        self._grasp_hold_origin = None

    def set_hand(self, closure, pointing=False):
        self._grasp_hold_origin = None
        profile = self.settings.hand_profile
        for i in self.hand:
            name = self.names[i]
            if "thumb_1_joint" in name:
                self.target[i] = profile.thumb_yaw_open + (profile.thumb_yaw_closed - profile.thumb_yaw_open) * closure
            elif "thumb_2_joint" in name:
                self.target[i] = profile.thumb_flexion * closure
            elif "index" in name and pointing:
                self.target[i] = 0
            else:
                self.target[i] = profile.finger_flexion * closure

    def set_grasp_hand(self, closure):
        """H1-2 pinch profile calibrated for the small box."""
        self.set_hand(closure)

    def close_from_current(self, delta):
        """Close flexion targets from the measured pose; keep thumb yaw fixed."""
        for i in self.hand:
            current = self.data.qpos[self.qadr[i]]
            goal = current if "thumb_1_joint" in self.names[i] else current + delta
            self.target[i] = np.clip(goal, *self.model.jnt_range[self.jids[i]])

"""Task-side inverse kinematics and joint-position command generation."""

import mujoco
import numpy as np
from h1_2_wbc.kinematics.ik import ArmIK

from h1_2_wbc.joints import actuator_groups


class TaskMotion:
    def __init__(self, model, metadata, settings):
        self.model, self.config = model, metadata
        self.data = mujoco.MjData(model)
        self.settings = settings.controller
        self.task_settings = settings.task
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
            or not np.isfinite(self.settings.ik.solve_elbow_clearance_weight)
            or self.settings.ik.solve_elbow_clearance_weight < 0
            or not np.isfinite(self.settings.ik.solve_elbow_outward_weight)
            or self.settings.ik.solve_elbow_outward_weight < 0
            or not np.isfinite(self.settings.ik.solve_shoulder_roll_weight)
            or self.settings.ik.solve_shoulder_roll_weight < 0
            or not np.isfinite(self.settings.ik.solve_shoulder_roll_scale)
            or self.settings.ik.solve_shoulder_roll_scale <= 0
            or int(self.settings.ik.solve_path_samples) <= 0
            or not np.isfinite(self.settings.ik.solve_path_position_weight)
            or self.settings.ik.solve_path_position_weight < 0
            or not np.isfinite(self.settings.ik.solve_path_position_scale)
            or self.settings.ik.solve_path_position_scale <= 0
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
        self.arm = np.array(
            [
                i
                for i, n in enumerate(self.names)
                if n.startswith("right_") and ("shoulder" in n or "elbow" in n or "wrist" in n)
            ]
        )
        self.arms = set(self.arm) | {self.names.index(self.names[i].replace("right_", "left_", 1)) for i in self.arm}
        self.robot, self.all_hand = actuator_groups(self.names)
        self.hand = np.array([i for i in self.all_hand if self.names[i].startswith("right_")], dtype=int)
        self.target = np.zeros(len(self.names))
        self._grasp_hold_origin = None
        self.arm_goal = None
        self.arm_posture_reference = None
        self.arm_joint_goal = None
        self.arm_solution = None
        self.ik = ArmIK(self.model, self.jids[self.arm], self.settings.ik)
        self.ik_method = str(self.settings.ik.method)
        if self.ik_method not in ("incremental", "solve_then_interpolate"):
            raise ValueError(
                "controller.ik.method must be 'incremental' or 'solve_then_interpolate'"
            )

    def update(self, state):
        """Update the controller's private kinematics from a detached observation."""
        self.data.qpos[:] = state.qpos
        self.data.qvel[:] = state.qvel
        self.data.time = state.time
        mujoco.mj_forward(self.model, self.data)

    def reset(self, state):
        """Compute initial robot posture; the caller chooses whether to apply it."""
        self.update(state)
        measured = self.data.qpos[self.qadr].copy()
        self.target[:] = measured
        self._grasp_hold_origin = None
        for name, value in self.settings.initial_arm.items():
            index = self.names.index(name)
            self.target[index] = float(np.clip(value, *self.model.jnt_range[self.jids[index]]))
        self.set_hand(0)
        self.arm_goal = None
        self.arm_posture_reference = None
        self.arm_joint_goal = None
        self.arm_solution = None
        return self.target.copy()

    def hold_current(self):
        """Use the measured posture as target without changing simulator state."""
        self.target[:] = self.data.qpos[self.qadr]
        self.arm_goal = None
        self.arm_posture_reference = None
        self.arm_joint_goal = None
        self.arm_solution = None

    def hold_arm_current(self):
        """Freeze only the arm at its measured posture, preserving hand targets."""
        self.target[self.arm] = self.data.qpos[self.qadr[self.arm]]
        self.arm_goal = None
        self.arm_posture_reference = None
        self.arm_joint_goal = None
        self.arm_solution = None

    def action(self):
        """Publish joint targets in the environment's named joint order."""
        if self.arm_goal is not None:
            position, rotation, site_name, orientation_site = self.arm_goal
            if self.ik_method == "incremental":
                self.target[self.arm] = self.ik.step(
                    self.data.qpos, position, rotation, site_name, orientation_site,
                    posture_reference=self.arm_posture_reference,
                )
            else:
                if self.arm_solution is None:
                    if self.arm_posture_reference is None:
                        self.arm_solution = self.ik.solve(
                            self.data.qpos, position, rotation, site_name, orientation_site
                        )
                    else:
                        self.ik._validate_interpolation_path(self.data.qpos, self.arm_posture_reference)
                        self.arm_solution = self.arm_posture_reference.copy()
                self.target[self.arm] = self.ik.interpolate(
                    self.data.qpos,
                    self.arm_solution,
                    self.target[self.arm],
                )
        elif self.arm_joint_goal is not None:
            for index, goal in self.arm_joint_goal.items():
                current = self.data.qpos[self.qadr[index]]
                self.target[index] = current + np.clip(goal - current, -self.settings.ik.max_step, self.settings.ik.max_step)
        return {
            "joint_position": self.target[self.robot].copy(),
            "hand_position": self.target[self.all_hand].copy(),
        }

    def elbow_clearance(self, data):
        return self.ik.elbow_clearance(data)

    def elbow_outward_offset(self, data):
        return self.ik.elbow_outward_offset(data)

    def move(self, position, site_name="grasp_site", rotation=None, orientation_site=False, *, posture_reference=None):
        """Set a Cartesian goal; each action computes one observed-state increment."""
        goal = (
            np.asarray(position, dtype=float).copy(),
            np.asarray(self.grasp_rotation if rotation is None else rotation, dtype=float).copy(),
            site_name,
            orientation_site,
        )
        changed = self.arm_goal is None or not (
            goal[2:] == self.arm_goal[2:]
            and np.array_equal(goal[0], self.arm_goal[0])
            and np.array_equal(goal[1], self.arm_goal[1])
        )
        self.arm_joint_goal = None
        self.arm_goal = goal
        self.arm_posture_reference = posture_reference
        if changed:
            self.arm_solution = None

    def move_arm_joints(self, positions):
        """Incrementally move selected arm joints from their measured positions."""
        goals = {}
        for name, position in positions.items():
            index = self.names.index(name)
            if index not in self.arms:
                raise ValueError(f"{name} is not an arm joint")
            goals[index] = float(np.clip(position, *self.model.jnt_range[self.jids[index]]))
        self.arm_goal = None
        self.arm_posture_reference = None
        self.arm_solution = None
        self.arm_joint_goal = goals

    def set_hand_targets(self, values, default=0.0):
        """Set the six active right-hand motors from a named saved pose."""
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

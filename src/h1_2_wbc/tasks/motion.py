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
        self.robot, self.all_hand = actuator_groups(self.names)
        self.hand = np.array([i for i in self.all_hand if self.names[i].startswith("right_")], dtype=int)
        self.target = np.zeros(len(self.names))
        self._grasp_hold_origin = None
        self.arm_goal = None
        self.arm_joint_goal = None
        self.ik = ArmIK(self.model, self.jids[self.arm], self.settings.ik)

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
        for name, value in self.settings.initial_left_arm.items():
            self.target[self.names.index(name)] = value
        self.set_hand(0)
        self.arm_goal = None
        self.arm_joint_goal = None
        return measured

    def hold_current(self):
        """Use the measured posture as target without changing simulator state."""
        self.target[:] = self.data.qpos[self.qadr]
        self.arm_goal = None
        self.arm_joint_goal = None

    def action(self):
        """Publish joint targets in the environment's named joint order."""
        if self.arm_goal is not None:
            position, rotation, site_name, orientation_site = self.arm_goal
            self.target[self.arm] = self.ik.step(self.data.qpos, position, rotation, site_name, orientation_site)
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

    def move(self, position, site_name="grasp_site", rotation=None, orientation_site=False):
        """Set a Cartesian goal; each action computes one observed-state increment."""
        self.arm_joint_goal = None
        self.arm_goal = (
            np.asarray(position, dtype=float).copy(),
            np.asarray(self.grasp_rotation if rotation is None else rotation, dtype=float).copy(),
            site_name,
            orientation_site,
        )

    def move_arm_joints(self, positions):
        """Incrementally move selected arm joints from their measured positions."""
        goals = {}
        for name, position in positions.items():
            index = self.names.index(name)
            if index not in self.arm:
                raise ValueError(f"{name} is not a right arm joint")
            goals[index] = float(np.clip(position, *self.model.jnt_range[self.jids[index]]))
        self.arm_goal = None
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

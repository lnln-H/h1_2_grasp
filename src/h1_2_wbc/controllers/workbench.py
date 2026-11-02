"""Task-side inverse kinematics and joint-position command generation."""

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from h1_2_wbc.joints import actuator_groups


class WorkbenchController:
    def __init__(self, model, metadata, settings):
        self.model, self.config = model, metadata
        self.data = mujoco.MjData(model)
        self.settings = settings.controller
        self.task_settings = settings.task
        self.grasp_rotation = np.array(self.settings.grasp_rotation)
        self.wall_rotation = np.array(self.settings.wall_rotation)
        self.ik_data = mujoco.MjData(self.model)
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
        self.hand_body = self.model.body("right_base_link").id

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
        task = self.task_settings
        self.target = self.solve_ik(
            np.array(task.observe),
            rotation=np.array(task.initial_rotation),
            site_name=task.initial_site,
            orientation_site=bool(task.get("initial_orientation_site", False)),
        )
        if bool(self.task_settings.get("initialize_at_target", True)):
            return self.target.copy()
        return measured

    def hold_current(self):
        """Use the measured posture as target without changing simulator state."""
        self.target[:] = self.data.qpos[self.qadr]

    def action(self):
        """Publish joint targets in the environment's named joint order."""
        return {
            "joint_position": self.target[self.robot].copy(),
            "hand_position": self.target[self.all_hand].copy(),
        }

    def solve_ik(self, position, rotation=None, site_name="grasp_site", orientation_site=False):
        """Only joint targets are returned; live robot qpos is never teleported."""
        rotation = self.grasp_rotation if rotation is None else rotation
        m, d = self.model, self.ik_data
        d.qpos[:] = self.data.qpos
        d.qpos[self.qadr] = self.target
        qa = self.qadr[self.arm]
        jids = self.jids[self.arm]
        cfg = self.settings.ik
        bounds = (m.jnt_range[jids, 0] + cfg.joint_margin, m.jnt_range[jids, 1] - cfg.joint_margin)
        seed = np.clip(self.target[self.arm], *bounds)
        sid = m.site(site_name).id

        def residual(q):
            d.qpos[qa] = q
            mujoco.mj_forward(m, d)
            dp = d.site_xpos[sid] - position
            current = d.site_xmat[sid].reshape(3, 3) if orientation_site else d.xmat[self.hand_body].reshape(3, 3)
            dr = Rotation.from_matrix(rotation @ current.T).as_rotvec()
            return np.r_[dp, cfg.orientation_weight * dr, cfg.regularization * (q - seed)]

        result = least_squares(
            residual,
            seed,
            bounds=bounds,
            max_nfev=cfg.max_nfev,
            ftol=cfg.tolerance,
            xtol=cfg.tolerance,
            gtol=cfg.tolerance,
        )
        target = self.target.copy()
        target[self.arm] = result.x
        error = np.linalg.norm(residual(result.x)[:3])
        if error > cfg.max_position_error:
            raise RuntimeError(f"IK target unreachable: residual {error:.3f} m")
        return target

    def move(self, position, site_name="grasp_site", rotation=None, orientation_site=False):
        self.target = self.solve_ik(
            np.asarray(position), rotation=rotation, site_name=site_name, orientation_site=orientation_site
        )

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

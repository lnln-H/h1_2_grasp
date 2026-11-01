"""关节 PD、重力补偿配置、逆运动学与手指目标控制。"""

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


class WorkbenchController:
    def __init__(self, environment):
        self.env = environment
        self.model, self.data, self.config = environment.model, environment.data, environment.config
        self.settings = environment.settings.controller
        self.grasp_rotation = np.array(self.settings.grasp_rotation)
        self.wall_rotation = np.array(self.settings.wall_rotation)
        self.switch_q = environment.switch_q
        self.ik_data = mujoco.MjData(self.model)
        self.names = [a["joint"] for a in self.config["actuators"]]
        self.jids = np.array([self.model.joint(n).id for n in self.names])
        self.qadr = self.model.jnt_qposadr[self.jids]
        self.vadr = self.model.jnt_dofadr[self.jids]
        self.kp = np.array([a["kp"] for a in self.config["actuators"]])
        self.kd = np.array([a["kd"] for a in self.config["actuators"]])
        self.limits = np.array([a["limit"] for a in self.config["actuators"]])
        self.arm = np.array(
            [
                i
                for i, n in enumerate(self.names)
                if n.startswith("right_") and ("shoulder" in n or "elbow" in n or "wrist" in n)
            ]
        )
        self.hand = np.array(
            [
                i
                for i, n in enumerate(self.names)
                if n.startswith("right_") and any(d in n for d in ("thumb_", "index_", "middle_", "ring_", "little_"))
            ]
        )
        self.target = np.zeros(len(self.names))
        self.command = self.target.copy()
        self.site = self.model.site("grasp_site").id
        self.hand_body = self.model.body("right_base_link").id
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        self.kp[:] = [a["kp"] for a in self.config["actuators"]]
        self.kd[:] = [a["kd"] for a in self.config["actuators"]]
        self.target[:] = 0
        # Keep the unused left arm beside the body and clear of the tabletop.
        for name, value in self.settings.initial_left_arm.items():
            self.target[self.names.index(name)] = value
        self.set_hand(0)
        rotation = self.wall_rotation if self.env.settings.task.name == "switch" else self.grasp_rotation
        site = "index_tip" if self.env.settings.task.name == "switch" else "grasp_site"
        self.target = self.solve_ik(np.array(self.env.settings.task.observe), rotation=rotation, site_name=site)
        self.command = self.target.copy()
        self.data.qpos[self.qadr] = self.target
        # Enforce mimic only during reset; stepping uses equality constraints.
        for e in range(self.model.neq):
            if self.model.eq_type[e] == mujoco.mjtEq.mjEQ_JOINT:
                a, b = self.model.eq_obj1id[e], self.model.eq_obj2id[e]
                x = self.data.qpos[self.model.jnt_qposadr[b]]
                self.data.qpos[self.model.jnt_qposadr[a]] = sum(self.model.eq_data[e, k] * x**k for k in range(5))
        mujoco.mj_forward(self.model, self.data)
        self.env.last_camera = -1.0
        self.env.switch_state = False
        self.env.reset_physics()

    def solve_ik(self, position, rotation=None, site_name="grasp_site"):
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
            current = d.xmat[self.hand_body].reshape(3, 3)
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

    def move(self, position, site_name="grasp_site", rotation=None):
        self.target = self.solve_ik(np.asarray(position), rotation=rotation, site_name=site_name)

    def set_hand(self, closure, pointing=False):
        self.kp[self.hand] = self.settings.hand.kp
        self.kd[self.hand] = self.settings.hand.kd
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
        """H1-2 pinch profile calibrated for the small box; arm gains unchanged."""
        self.set_hand(closure)

    def close_from_current(self, delta):
        """Close flexion targets from the measured pose; keep thumb yaw fixed."""
        for i in self.hand:
            current = self.data.qpos[self.qadr[i]]
            goal = current if "thumb_1_joint" in self.names[i] else current + delta
            self.target[i] = np.clip(goal, *self.model.jnt_range[self.jids[i]])

    def compute_torques(self):
        dt = self.env.control_dt
        speeds = np.full(len(self.names), self.settings.joint_speed)
        speeds[self.hand] = self.settings.hand.speed
        delta = np.clip(self.target - self.command, -speeds * dt, speeds * dt)
        self.command += delta
        # gravcomp=1 is enabled for every robot body; do not add gravity twice.
        tau = self.kp * (self.command - self.data.qpos[self.qadr]) - self.kd * self.data.qvel[self.vadr]
        return np.clip(tau, -self.limits, self.limits)

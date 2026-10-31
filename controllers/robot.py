"""关节 PD、重力补偿配置、逆运动学与手指目标控制。"""
import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from environment.world import Environment, ROOT
from controllers.constants import GRASP_ROTATION, WALL_ROTATION
from controllers.vision import WristVision


class Workbench(WristVision, Environment):
    def __init__(self):
        super().__init__()
        self.ik_data = mujoco.MjData(self.model)
        self.names = [a['joint'] for a in self.config['actuators']]
        self.jids = np.array([self.model.joint(n).id for n in self.names])
        self.qadr = self.model.jnt_qposadr[self.jids]
        self.vadr = self.model.jnt_dofadr[self.jids]
        self.kp = np.array([a['kp'] for a in self.config['actuators']])
        self.kd = np.array([a['kd'] for a in self.config['actuators']])
        self.limits = np.array([a['limit'] for a in self.config['actuators']])
        self.arm = np.array([i for i, n in enumerate(self.names) if n.startswith('right_') and ('shoulder' in n or 'elbow' in n or 'wrist' in n)])
        self.hand = np.array([i for i, n in enumerate(self.names) if n.startswith('R_')])
        self.target = np.zeros(len(self.names))
        self.command = self.target.copy()
        self.site = self.model.site('grasp_site').id
        self.hand_body = self.model.body('R_hand_base_link').id
        self.observation = None
        self.switch_observation = None
        self.reset()


    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        self.kp[:] = [a['kp'] for a in self.config['actuators']]
        self.kd[:] = [a['kd'] for a in self.config['actuators']]
        self.target[:] = 0
        # Keep the unused left arm beside the body and clear of the tabletop.
        for name, value in [('left_shoulder_pitch_joint', 1.0), ('left_shoulder_roll_joint', .2), ('left_elbow_joint', 0.)]:
            resolved = name if name in self.names else name.replace('_elbow_joint', '_elbow_pitch_joint')
            self.target[self.names.index(resolved)] = value
        self.set_hand(0)
        self.target = self.solve_ik(np.array(self.config['wall_observe_tip']),
                                    rotation=WALL_ROTATION, site_name='index_tip')
        self.command = self.target.copy()
        self.data.qpos[self.qadr] = self.target
        # Enforce mimic only during reset; stepping uses equality constraints.
        for e in range(self.model.neq):
            if self.model.eq_type[e] == mujoco.mjtEq.mjEQ_JOINT:
                a, b = self.model.eq_obj1id[e], self.model.eq_obj2id[e]
                x = self.data.qpos[self.model.jnt_qposadr[b]]
                self.data.qpos[self.model.jnt_qposadr[a]] = sum(self.model.eq_data[e, k] * x**k for k in range(5))
        self.data.qpos[self.switch_q] = -.28
        mujoco.mj_forward(self.model, self.data)
        self.last_camera = -1.
        self.observation = None
        self.switch_observation = None
        self.switch_state = False


    def solve_ik(self, position, rotation=GRASP_ROTATION, site_name='grasp_site'):
        """Only joint targets are returned; live robot qpos is never teleported."""
        m, d = self.model, self.ik_data
        d.qpos[:] = self.data.qpos
        d.qpos[self.qadr] = self.target
        qa = self.qadr[self.arm]
        jids = self.jids[self.arm]
        bounds = (m.jnt_range[jids, 0] + .005, m.jnt_range[jids, 1] - .005)
        seed = np.clip(self.target[self.arm], *bounds)
        sid = m.site(site_name).id

        def residual(q):
            d.qpos[qa] = q
            mujoco.mj_forward(m, d)
            dp = d.site_xpos[sid] - position
            current = d.xmat[self.hand_body].reshape(3, 3)
            dr = Rotation.from_matrix(rotation @ current.T).as_rotvec()
            return np.r_[dp, .10 * dr, .003 * (q - seed)]

        result = least_squares(residual, seed, bounds=bounds, max_nfev=100,
                               ftol=1e-6, xtol=1e-6, gtol=1e-6)
        target = self.target.copy()
        target[self.arm] = result.x
        error = np.linalg.norm(residual(result.x)[:3])
        if error > .025:
            raise RuntimeError(f'IK target unreachable: residual {error:.3f} m')
        return target


    def move(self, position, site_name='grasp_site', rotation=GRASP_ROTATION):
        self.target = self.solve_ik(np.asarray(position), rotation=rotation, site_name=site_name)


    def set_hand(self, closure, pointing=False):
        self.kp[self.hand] = 1.4
        self.kd[self.hand] = .045
        for i in self.hand:
            name = self.names[i]
            if 'thumb_proximal_yaw' in name:
                self.target[i] = 1.2
            elif 'thumb_proximal_pitch' in name:
                self.target[i] = .10 * closure
            elif 'index' in name and pointing:
                self.target[i] = 0
            else:
                self.target[i] = 1.20 * closure


    def set_grasp_hand(self, closure):
        """H1-2 pinch profile calibrated for the small box; arm gains unchanged."""
        self.set_hand(closure)
        self.kp[self.hand], self.kd[self.hand] = 2.5, .07
        for i in self.hand:
            name = self.names[i]
            self.target[i] = (1.299 if 'yaw' in name else
                              .08*closure if 'thumb' in name else 1.0*closure)


    def step(self):
        dt = self.model.opt.timestep
        speeds = np.full(len(self.names), .65)
        speeds[self.hand] = .55
        delta = np.clip(self.target - self.command, -speeds * dt, speeds * dt)
        self.command += delta
        # gravcomp=1 is enabled for every robot body; do not add gravity twice.
        tau = self.kp * (self.command - self.data.qpos[self.qadr]) - self.kd * self.data.qvel[self.vadr]
        self.step_physics(np.clip(tau, -self.limits, self.limits))

    def render_camera(self, force=False):
        if not force and self.data.time - self.last_camera < 1 / 20:
            return self.last_rgb
        rgb, depth = self.capture_camera()
        self.observation = self.estimate_object(rgb, depth)
        self.switch_observation = self.estimate_switch(rgb, depth)
        return rgb



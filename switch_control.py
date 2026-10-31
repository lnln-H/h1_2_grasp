"""Physics controller, kinematics and RGB-D perception. No object attachments."""
from pathlib import Path
import json

import cv2
import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent
# Hand -Y is finger extension, -X is inward palm normal.
GRASP_ROTATION = (np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]]) @
                  Rotation.from_rotvec([0., 0., .6]).as_matrix())
TOP_ROTATION = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])
WALL_ROTATION = TOP_ROTATION.copy()


class Workbench:
    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path(str(ROOT / 'wall_switch_scene.xml'))
        self.data = mujoco.MjData(self.model)
        self.ik_data = mujoco.MjData(self.model)
        self.config = json.loads((ROOT / 'wall_switch_robot.json').read_text())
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
        self.object_body = self.model.body('object').id
        self.object_geom = self.model.geom('object_geom').id
        self.switch_j = self.model.joint('switch_hinge').id
        self.switch_q = self.model.jnt_qposadr[self.switch_j]
        self.switch_v = self.model.jnt_dofadr[self.switch_j]
        self.renderer = None
        self.last_rgb = None
        self.last_depth = None
        self.observation = None
        self.switch_observation = None
        self.last_camera = -1.
        self.switch_state = False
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
        self.data.ctrl[:] = np.clip(tau, -self.limits, self.limits)
        self.data.qfrc_applied[:] = 0
        theta = self.data.qpos[self.switch_q]
        # Double-well potential: stable +/-0.28 rad, unstable middle.
        self.data.qfrc_applied[self.switch_v] = 1.2 * theta * (.28**2 - theta**2)
        mujoco.mj_step(self.model, self.data)
        if theta > .16:
            self.switch_state = True
        elif theta < -.16:
            self.switch_state = False
        led = self.model.geom('switch_led').id
        self.model.geom_rgba[led] = [.05, .85, .3, 1] if self.switch_state else [.55, .12, .08, 1]

    def render_camera(self, force=False):
        if not force and self.data.time - self.last_camera < 1 / 20:
            return self.last_rgb
        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.model, height=480, width=640)
        self.renderer.update_scene(self.data, camera='wrist_camera')
        rgb = self.renderer.render().copy()
        self.renderer.enable_depth_rendering()
        self.renderer.update_scene(self.data, camera='wrist_camera')
        depth = self.renderer.render().copy()
        self.renderer.disable_depth_rendering()
        self.last_rgb, self.last_depth = rgb, depth
        self.last_camera = self.data.time
        self.observation = self.estimate_object(rgb, depth)
        self.switch_observation = self.estimate_switch(rgb, depth)
        return rgb

    def pixels_to_world(self, xx, yy, depth):
        """Depth + calibrated camera pose from robot FK; no target body pose."""
        cam = self.model.camera('wrist_camera').id
        height, width = depth.shape
        focal = .5 * height / np.tan(np.deg2rad(self.model.cam_fovy[cam]) / 2)
        z = depth[yy, xx]
        points = np.column_stack([(xx - (width-1)/2)*z/focal,
                                   -(yy - (height-1)/2)*z/focal, -z])
        return points @ self.data.cam_xmat[cam].reshape(3, 3).T + self.data.cam_xpos[cam]

    def estimate_switch(self, rgb, depth):
        """Blue rectangular wall-switch frame -> RGB-D plane and frame pose.

        Uses no simulator body/site pose, object segmentation IDs or hinge angle.
        Colour is an explicit baseline appearance prior, not general recognition.
        """
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        mask = ((hsv[:, :, 0] > 98) & (hsv[:, :, 0] < 125) &
                (hsv[:, :, 1] > 110) & (hsv[:, :, 2] > 45) &
                (depth > .035) & (depth < 1.5)).astype(np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        if count < 2:
            return None
        best = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
        if stats[best, cv2.CC_STAT_AREA] < 80:
            return None
        yy, xx = np.where(labels == best)
        points = self.pixels_to_world(xx, yy, depth)
        # The frame front plane dominates its thin side faces.
        mid = np.median(points, axis=0)
        _, _, vt = np.linalg.svd(points - mid, full_matrices=False)
        normal = vt[-1]
        distances = (points - mid) @ normal
        plane = points[np.abs(distances - np.median(distances)) < .003]
        if len(plane) < 60:
            return None
        mid = np.mean(plane, axis=0)
        _, _, vt = np.linalg.svd(plane-mid, full_matrices=False)
        normal = vt[-1]
        cam = self.model.camera('wrist_camera').id
        if np.dot(normal, self.data.cam_xpos[cam]-mid) < 0:
            normal = -normal
        up = np.array([0., 0., 1.]) - normal[2]*normal
        if np.linalg.norm(up) < .7:
            return None
        up /= np.linalg.norm(up)
        right = np.cross(up, normal)
        u, v = plane @ right, plane @ up
        ulo, uhi = np.percentile(u, [1, 99])
        vlo, vhi = np.percentile(v, [1, 99])
        width, height = uhi-ulo, vhi-vlo
        # Reject small blue highlights, large walls and incomplete edge crops.
        if not (.075 < width < .15 and .075 < height < .15):
            return None
        if xx.min() < 3 or xx.max() > rgb.shape[1]-4 or yy.min() < 3 or yy.max() > rgb.shape[0]-4:
            return None
        # Fit the known square frame perimeter, rather than taking the visible
        # bounding-box center: a finger can occlude one edge at close range.
        initial = np.array([(ulo+uhi)/2, (vlo+vhi)/2])
        fit = least_squares(
            lambda c: np.maximum(np.abs(u-c[0]), np.abs(v-c[1]))-.0505,
            initial, bounds=(initial-.04, initial+.04),
            loss='soft_l1', f_scale=.002, max_nfev=60)
        frame_rms = float(np.sqrt(np.mean(fit.fun**2)))
        if frame_rms > .005:
            return None
        center = fit.x[0]*right + fit.x[1]*up + np.median(plane@normal)*normal
        # Estimate rocker state from its white face depth gradient. Static face
        # border is excluded by an inner ROI; black I/O marks are excluded by HSV.
        neutral = (hsv[:, :, 1] < 70) & (hsv[:, :, 2] > 100) & (depth > .035) & (depth < 1.5)
        roi = np.zeros(depth.shape, dtype=bool)
        roi[yy.min():yy.max()+1, xx.min():xx.max()+1] = True
        neutral &= roi
        ys, xs = np.where(neutral)
        cloud = self.pixels_to_world(xs, ys, depth)
        delta = cloud-center
        du, dv, dn = delta@right, delta@up, delta@normal
        valid = (np.abs(du) < .018) & (np.abs(dn) < .05)
        top = dn[valid & (dv > .013) & (dv < .028)]
        bottom = dn[valid & (dv < -.013) & (dv > -.028)]
        state, slope = None, None
        if len(top) > 12 and len(bottom) > 12:
            slope = float(np.median(top)-np.median(bottom))
            if slope < -.005:
                state = True
            elif slope > .005:
                state = False
        return dict(center=center, normal=normal, up=up, width=width, height=height,
                    state=state, rocker_depth_difference=slope,
                    frame_fit_rms=frame_rms,
                    plane_rms=float(np.std((plane-center)@normal)), pixels=len(plane),
                    bbox=[int(xx.min()), int(yy.min()), int(xx.max()), int(yy.max())],
                    time=float(self.data.time))

    def estimate_object(self, rgb, depth):
        # Only rendered RGB, depth and camera extrinsics are used here.
        # No object xpos / segmentation IDs enter perception or grasp planning.
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        mask = (((hsv[:, :, 0] < 12) | (hsv[:, :, 0] > 170)) &
                (hsv[:, :, 1] > 125) & (hsv[:, :, 2] > 70) &
                (depth > .025) & (depth < 1.2)).astype(np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        if count < 2:
            return None
        best = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
        if stats[best, cv2.CC_STAT_AREA] < 35:
            return None
        yy, xx = np.where(labels == best)
        z = depth[yy, xx]
        # MuJoCo/OpenGL camera: x right, y up, -z forward.
        cam = self.model.camera('wrist_camera').id
        focal = .5 * rgb.shape[0] / np.tan(np.deg2rad(self.model.cam_fovy[cam]) / 2)
        pcam = np.column_stack([(xx - (rgb.shape[1]-1)/2) * z/focal,
                               -(yy - (rgb.shape[0]-1)/2) * z/focal, -z])
        rotation = self.data.cam_xmat[cam].reshape(3, 3)
        points = pcam @ rotation.T + self.data.cam_xpos[cam]
        # Known box dimensions and tabletop: estimate XY from visible surface
        # bounds, fix center height at table + half box height.
        lo, hi = np.percentile(points, [3, 97], axis=0)
        center = (lo + hi) / 2
        center[2] = self.config['table_height'] + .02
        return {'position': center, 'pixels': len(xx),
                'bbox': [int(xx.min()), int(yy.min()), int(xx.max()), int(yy.max())]}

    def hand_contacts(self):
        contacts = []
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            if self.object_geom not in (c.geom1, c.geom2):
                continue
            other = c.geom2 if c.geom1 == self.object_geom else c.geom1
            body_name = self.model.body(self.model.geom_bodyid[other]).name
            if body_name.startswith('R_'):
                force = np.zeros(6)
                mujoco.mj_contactForce(self.model, self.data, i, force)
                contacts.append((body_name, float(force[0])))
        return contacts

    def opposing_contacts(self):
        contacts = [(name, force) for name, force in self.hand_contacts() if force > .01]
        return (any('thumb' in name for name, _ in contacts) and
                any('thumb' not in name for name, _ in contacts))

    def close(self):
        if self.renderer is not None:
            self.renderer.close()

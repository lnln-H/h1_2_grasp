"""完整机器人环境、物理接触、开关机构和腕部相机采集。"""
from pathlib import Path
import json
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


class Environment:
    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path(str(ROOT / 'environment/scene.xml'))
        self.data = mujoco.MjData(self.model)
        self.config = json.loads((ROOT / 'environment/robot_config.json').read_text())
        self.object_body = self.model.body('object').id
        self.object_geom = self.model.geom('object_geom').id
        self.switch_j = self.model.joint('switch_hinge').id
        self.switch_q = self.model.jnt_qposadr[self.switch_j]
        self.switch_v = self.model.jnt_dofadr[self.switch_j]
        self.renderer = None
        self.last_rgb = self.last_depth = None
        self.last_camera = -1.
        self.switch_state = False

    def step_physics(self, torques):
        """施加电机力矩及双稳态开关力矩，推进一个 2 ms 物理步。"""
        self.data.ctrl[:] = torques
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


    def capture_camera(self):
        """采集模拟 RGB 和深度；目标识别由控制器完成。"""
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
        return rgb, depth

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



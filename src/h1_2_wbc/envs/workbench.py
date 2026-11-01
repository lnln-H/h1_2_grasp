"""完整机器人环境、物理接触、开关机构和腕部相机采集。"""

import json
from pathlib import Path

import mujoco
import numpy as np

from h1_2_wbc.models import robot_fingerprint
from h1_2_wbc.paths import ASSET_DIR, WORKBENCH_DIR

from .build_workbench import build, scene_fingerprint


class WorkbenchEnvironment:
    def __init__(self, scene_dir=None):
        scene_dir = Path(scene_dir) if scene_dir is not None else WORKBENCH_DIR
        config_path = scene_dir / "robot_config.json"
        config = json.loads(config_path.read_text()) if config_path.exists() else {}
        if (
            not (scene_dir / "scene.xml").exists()
            or config.get("asset_root") != str(ASSET_DIR)
            or config.get("robot_fingerprint") != robot_fingerprint()
            or config.get("scene_fingerprint") != scene_fingerprint()
        ):
            build(scene_dir)
        self.model = mujoco.MjModel.from_xml_path(str(scene_dir / "scene.xml"))
        self.data = mujoco.MjData(self.model)
        self.config = json.loads((scene_dir / "robot_config.json").read_text())
        self.object_body = self.model.body("object").id
        self.object_geom = self.model.geom("object_geom").id
        self.switch_j = self.model.joint("switch_hinge").id
        self.switch_q = self.model.jnt_qposadr[self.switch_j]
        self.switch_v = self.model.jnt_dofadr[self.switch_j]
        self.renderer = None
        self.last_rgb = self.last_depth = None
        self.last_camera = -1.0
        self.switch_state = False

    def step_physics(self, torques):
        """施加电机力矩及双稳态开关力矩，推进一个 2 ms 物理步。"""
        self.data.ctrl[:] = torques
        self.data.qfrc_applied[:] = 0
        theta = self.data.qpos[self.switch_q]
        # Double-well potential: stable +/-0.28 rad, unstable middle.
        self.data.qfrc_applied[self.switch_v] = 1.2 * theta * (0.28**2 - theta**2)
        mujoco.mj_step(self.model, self.data)
        if theta > 0.16:
            self.switch_state = True
        elif theta < -0.16:
            self.switch_state = False
        led = self.model.geom("switch_led").id
        self.model.geom_rgba[led] = [0.05, 0.85, 0.3, 1] if self.switch_state else [0.55, 0.12, 0.08, 1]

    def capture_camera(self):
        """采集模拟 RGB 和深度；目标识别由控制器完成。"""
        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.model, height=480, width=640)
        self.renderer.update_scene(self.data, camera="wrist_camera")
        rgb = self.renderer.render().copy()
        self.renderer.enable_depth_rendering()
        self.renderer.update_scene(self.data, camera="wrist_camera")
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
            if body_name.startswith("right_") and any(
                d in body_name for d in ("base_link", "palm", "thumb", "index", "middle", "ring", "little")
            ):
                force = np.zeros(6)
                mujoco.mj_contactForce(self.model, self.data, i, force)
                contacts.append((body_name, float(force[0])))
        return contacts

    def opposing_contacts(self):
        contacts = [(name, force) for name, force in self.hand_contacts() if force > 0.01]
        return any("thumb" in name for name, _ in contacts) and any("thumb" not in name for name, _ in contacts)

    def close(self):
        if self.renderer is not None:
            self.renderer.close()

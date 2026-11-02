"""Newton ViewerGL front end for the editable MuJoCo hand environment."""

from __future__ import annotations

import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import newton
import newton.viewer
import numpy as np
import pyglet
import warp as wp

from h1_2_wbc.apps.contact_visualization import MuJoCoContactDisplay
from h1_2_wbc.envs.hand import migrated_pose_path
from h1_2_wbc.envs.render_geometry import show_scene_geometry
from h1_2_wbc.paths import ASSET_DIR
from h1_2_wbc.transforms import quat_rpy, rpy_quat


def _render_model(side):
    """Import the compiled hand scene for rendering; dynamics stay in the editor."""
    path = ASSET_DIR / f"hand_grasp/{side}_scene.xml"
    source = mujoco.MjModel.from_xml_path(str(path))
    with tempfile.TemporaryDirectory(prefix="h1-hand-view-") as tmp:
        flat = Path(tmp) / "scene.xml"
        mujoco.mj_saveLastXML(str(flat), source)
        tree = ET.parse(flat)
        for mesh in tree.findall("asset/mesh"):
            mesh.set("file", str((ASSET_DIR / "h1_2/meshes" / Path(mesh.get("file")).name).resolve()))
        tree.write(flat, encoding="utf-8", xml_declaration=True)
        builder = newton.ModelBuilder()
        builder.add_mjcf(str(flat), skip_equality_constraints=True, collapse_fixed_joints=False)
        show_scene_geometry(builder, "hand_mount")
        return builder.finalize(device="cpu")


class HandViewer(newton.viewer.ViewerGL):
    """ViewerGL with hand editing callbacks and the original pause/restore workflow."""

    def __init__(self, editor, pose_path, *, fps=50):
        self.editor = editor
        self.pose_path = Path(pose_path)
        self.frame_dt = 1 / fps
        self.drag = None
        self.selected = "none"
        self.status = "Paused - adjust hand, then Run grasp"
        self.render_model = _render_model(editor.side)
        self.render_state = self.render_model.state()
        self.body_ids = []
        for label in self.render_model.body_label:
            name = label.rsplit("/", 1)[-1]
            try:
                self.body_ids.append(editor.model.body(name).id)
            except KeyError as error:
                raise ValueError(f"Viewer body {name!r} has no matching hand body") from error
        super().__init__(width=1360, height=980, paused=not editor.simulating)
        self.renderer.set_title(f"H1-2 {editor.side} hand | Newton ViewerGL")
        self.set_model(self.render_model)
        self.show_contacts = editor.settings.show_contacts
        self.contact_display = MuJoCoContactDisplay(
            self, editor.model, editor.data, editor.settings.simulation.contact_visualization
        )
        self.set_camera(wp.vec3(0.42, -0.42, 0.35))
        self.camera.look_at((0.0, 0.0, 0.07))
        self.picking_enabled = False
        self.register_ui_callback(self._draw_controls)
        self.set_reset_callback(self._reset)

    def _reset(self):
        self.editor.reset()
        self._paused = True
        self.drag = None
        self.status = "Scene reset"

    def _set_paused(self, paused):
        """Viewer play/pause and Space use the editor's prepared-pose semantics."""
        if paused == (not self.editor.simulating):
            return
        try:
            self.drag = None
            if paused:
                self.editor.set_simulating(False)
                self.status = "Paused - prepared hand and block restored"
            else:
                self.editor.save(self.pose_path)
                self.editor.start_grasp_test()
                self.status = "PD close +0.1 rad, hold thumb yaw, then lift"
        except (OSError, ValueError, KeyError, TypeError) as error:
            self._paused = not self.editor.simulating
            self.status = str(error)
            print(f"Action failed: {error}")

    def _action(self, name):
        try:
            if name == "reset":
                self._reset()
            elif name == "save":
                self.editor.save(self.pose_path)
                self.status = f"Saved: {self.pose_path.name}"
            elif name == "load":
                source = self.pose_path
                migrated = self.editor.load(source)
                if migrated:
                    self.pose_path = migrated_pose_path(source)
                self._paused = True
                self.drag = None
                self.status = (
                    f"Object size changed; check contacts. Saving to {self.pose_path.name}"
                    if migrated
                    else f"Loaded: {self.pose_path.name}"
                )
            elif name in ("open", "close"):
                if self.editor.simulating:
                    raise ValueError("Pause before adjusting the fingers")
                self.editor.targets[:] = (
                    np.clip(0, self.editor.limits[:, 0], self.editor.limits[:, 1])
                    if name == "open"
                    else self.editor.limits[:, 1]
                )
                self.editor.refresh()
                self.status = "Fingers " + name
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.status = str(error)
            print(f"Action failed: {error}")

    def _draw_controls(self, imgui):
        imgui.separator()
        imgui.text(f"{self.editor.side.upper()} HAND / 6 ACTIVE JOINTS")
        imgui.text("RUNNING" if self.editor.simulating else "PAUSED / POSE EDIT")
        imgui.text_wrapped(self.status)
        if imgui.button("Pause [Space]" if self.editor.simulating else "Run grasp [Space]"):
            self._paused = self.editor.simulating
        imgui.same_line()
        if imgui.button("Reset [R]"):
            self._action("reset")
        if imgui.button("Save [S]"):
            self._action("save")
        imgui.same_line()
        if imgui.button("Load [L]"):
            self._action("load")
        if imgui.button("Open fingers"):
            self._action("open")
        imgui.same_line()
        if imgui.button("Close fingers"):
            self._action("close")
        xyz, quat = self.editor.hand_in_block()
        imgui.text(f"Hand in object (m): {xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}")
        imgui.text(f"Quat wxyz: {quat[0]:.3f}, {quat[1]:.3f}, {quat[2]:.3f}, {quat[3]:.3f}")
        imgui.text(f"Selected: {self.selected}")
        imgui.text_wrapped("Drag palm or finger. Shift + drag rotates hand. Middle drag orbits camera.")
        if not self.editor.simulating:
            position = self.editor.position.copy()
            for i, (name, low, high) in enumerate((("X", -0.4, 0.4), ("Y", -0.4, 0.4), ("Z", 0.02, 0.5))):
                changed, value = imgui.slider_float(f"Hand {name} (m)", float(position[i]), low, high, "%.3f")
                if changed:
                    self.editor.position[i] = value
                    self.editor.refresh()
            rpy = np.degrees(quat_rpy(self.editor.quaternion))
            for i, name in enumerate(("Roll", "Pitch", "Yaw")):
                bound = 89.9 if i == 1 else 180.0
                changed, value = imgui.slider_float(f"{name} (deg)", float(rpy[i]), -bound, bound, "%.1f")
                if changed:
                    rpy[i] = value
                    self.editor.quaternion[:] = rpy_quat(np.radians(rpy))
                    self.editor.refresh()
            for i, name in enumerate(self.editor.joint_names):
                low, high = np.degrees(self.editor.limits[i])
                name = name.removeprefix(self.editor.side + "_").replace("_joint", "")
                changed, value = imgui.slider_float(
                    name + " (deg)", float(np.degrees(self.editor.targets[i])), float(low), float(high), "%.1f"
                )
                if changed:
                    self.editor.set_joint(i, np.radians(value))
                    self.editor.refresh()
        result = self.editor.grasp_result
        if result is not None:
            imgui.text(f"Last grasp: {'PASS' if result['success'] else 'FAIL'}")
            imgui.text(f"Block lift: {result['block_lift_m'] * 100:.1f} cm")

    def on_key_press(self, symbol, modifiers):
        if self.gui and self.gui.is_keyboard_capturing():
            return super().on_key_press(symbol, modifiers)
        actions = {pyglet.window.key.R: "reset", pyglet.window.key.S: "save", pyglet.window.key.L: "load"}
        if symbol in actions:
            self._action(actions[symbol])
        else:
            super().on_key_press(symbol, modifiers)

    def on_mouse_press(self, x, y, button, modifiers):
        if (
            button != pyglet.window.mouse.LEFT
            or self.editor.simulating
            or (self.gui and self.gui.should_ignore_mouse_input())
        ):
            return super().on_mouse_press(x, y, button, modifiers)
        fb_x, fb_y = self._to_framebuffer_coords(x, y)
        origin, direction = self.camera.get_world_ray(fb_x, fb_y)
        origin, direction = np.asarray(origin, dtype=np.float64), np.asarray(direction, dtype=np.float64)
        geom = np.array([-1], dtype=np.int32)
        groups = np.array([1, 1, 1, 0, 1, 1], dtype=np.uint8)
        distance = mujoco.mj_ray(self.editor.model, self.editor.data, origin, direction, groups, True, -1, geom)
        if distance < 0 or geom[0] < 0:
            self.selected = "none"
            return super().on_mouse_press(x, y, button, modifiers)
        body = int(self.editor.model.geom_bodyid[geom[0]])
        if body != self.editor.hand_id and not self.editor.finger_chain(body):
            self.selected = "none"
            return super().on_mouse_press(x, y, button, modifiers)
        self.selected = self.editor.model.body(body).name
        point = origin + distance * direction
        up = np.asarray(self.camera.get_up(), dtype=np.float64)
        right = np.asarray(self.camera.get_right(), dtype=np.float64)
        _, height = self.renderer.window.get_size()
        scale = 2 * np.tan(np.radians(self.camera.fov) / 2) * distance / max(height, 1)
        rotate = bool(modifiers & pyglet.window.key.MOD_SHIFT)
        self.drag = dict(
            kind="rotate" if rotate else "finger" if self.editor.finger_chain(body) else "hand",
            start=(x, y),
            body=body,
            point=point,
            local=self.editor.data.xmat[body].reshape(3, 3).T @ (point - self.editor.data.xpos[body]),
            position=self.editor.position.copy(),
            quaternion=self.editor.quaternion.copy(),
            up=up,
            right=right,
            scale=scale,
        )

    def on_mouse_drag(self, x, y, dx, dy, buttons, modifiers):
        if self.drag is None or self.editor.simulating:
            return super().on_mouse_drag(x, y, dx, dy, buttons, modifiers)
        drag = self.drag
        dx, dy = x - drag["start"][0], y - drag["start"][1]
        shift = drag["scale"] * (dx * drag["right"] + dy * drag["up"])
        if drag["kind"] == "finger":
            self.editor.drag_finger(drag["body"], drag["local"], drag["point"] + shift)
            return
        if drag["kind"] == "hand":
            self.editor.position[:] = drag["position"] + shift
        else:
            vector = (dx * drag["up"] - dy * drag["right"]) * 0.008
            angle = np.linalg.norm(vector)
            delta = np.array([1.0, 0, 0, 0])
            if angle > 1e-10:
                mujoco.mju_axisAngle2Quat(delta, vector / angle, angle)
            mujoco.mju_mulQuat(self.editor.quaternion, delta, drag["quaternion"])
        self.editor.refresh()

    def on_mouse_release(self, x, y, button, modifiers):
        self.drag = None
        return super().on_mouse_release(x, y, button, modifiers)

    def _sync_render_state(self):
        ids = self.body_ids
        poses = np.empty((len(ids), 7), dtype=np.float32)
        poses[:, :3] = self.editor.data.xpos[ids]
        poses[:, 3:6] = self.editor.data.xquat[ids, 1:4]
        poses[:, 6] = self.editor.data.xquat[ids, 0]
        self.render_state.body_q.assign(poses)

    def run(self, frames=None):
        count = 0
        try:
            while self.is_running() and (frames is None or count < frames):
                start = time.monotonic()
                self._set_paused(self.is_paused())
                self.editor.tick(self.frame_dt)
                self._sync_render_state()
                self.begin_frame(float(self.editor.data.time))
                self.log_state(self.render_state)
                self.contact_display.draw()
                self.end_frame()
                count += 1
                time.sleep(max(0.0, self.frame_dt - (time.monotonic() - start)))
        finally:
            try:
                self.editor.save(self.pose_path)
            except OSError as error:
                print(f"Could not save prepared pose: {error}")
            self.close()

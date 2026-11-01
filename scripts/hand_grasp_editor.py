"""Standalone GLFW/MuJoCo hand grasp editor. Run with uv run python scripts/hand_grasp_editor.py."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import glfw
import mujoco
import numpy as np

from h1_2_wbc.paths import PROJECT_DIR as ROOT
from h1_2_wbc.runtime.hand_editor import GraspEditor
from h1_2_wbc.transforms import quat_rpy, rpy_quat


class Window:
    PANEL = 380
    FRAME_DT = 1 / 50

    def __init__(self, editor, pose_path):
        self.editor = editor
        self.pose_path = Path(pose_path)
        self.drag = None
        self.scroll = 0.0
        self.status = "PD close, lift, hold" if editor.simulating else "Paused - adjust hand, then Run grasp"
        self.selected = "none"
        if not glfw.init():
            raise RuntimeError(
                "GLFW cannot initialize. A graphical desktop is required; use --headless for validation."
            )
        monitor = glfw.get_primary_monitor()
        area = glfw.get_monitor_workarea(monitor) if monitor else (0, 0, 1440, 1080)
        self.window = glfw.create_window(
            min(1360, area[2] - 60),
            min(980, area[3] - 60),
            f"H1_2 {editor.side} hand | MuJoCo grasp editor",
            None,
            None,
        )
        if not self.window:
            glfw.terminate()
            raise RuntimeError("Cannot create an OpenGL window")
        glfw.set_window_size_limits(self.window, 980, 640, glfw.DONT_CARE, glfw.DONT_CARE)
        glfw.make_context_current(self.window)
        # Pace rendering at 50 Hz independently of the monitor refresh rate.
        glfw.swap_interval(0)
        self.scene = mujoco.MjvScene(editor.model, maxgeom=3000)
        self.camera = mujoco.MjvCamera()
        self.camera.lookat[:] = (0, 0, 0.07)
        self.camera.distance = 0.60
        self.camera.azimuth = 125
        self.camera.elevation = -27
        self.option = mujoco.MjvOption()
        self.option.geomgroup[3] = 0
        self.option.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = True
        self.option.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = False
        self.context = mujoco.MjrContext(editor.model, 100)
        self.update_font()
        glfw.set_mouse_button_callback(self.window, self.mouse_button)
        glfw.set_cursor_pos_callback(self.window, self.mouse_move)
        glfw.set_scroll_callback(self.window, self.mouse_scroll)
        glfw.set_key_callback(self.window, self.key)

    def dimensions(self):
        w, h = glfw.get_window_size(self.window)
        fw, fh = glfw.get_framebuffer_size(self.window)
        return w, h, fw / w, fh / h

    def update_font(self):
        # Overlay fonts are measured in framebuffer pixels. Recompute their size
        # when moving between monitors so logical text size stays consistent.
        _, _, sx, sy = self.dimensions()
        target = 100 * max(sx, sy)
        scale = min((50, 100, 150, 200, 250, 300), key=lambda value: abs(value - target))
        if self.context.fontScale != scale:
            mujoco.mjr_changeFont(scale, self.context)

    def rect(self, x, y, w, h):
        _, wh, sx, sy = self.dimensions()
        return mujoco.MjrRect(round(x * sx), round((wh - y - h) * sy), round(w * sx), round(h * sy))

    def scene_rect(self):
        w, h, _, _ = self.dimensions()
        return self.rect(0, 0, w - self.PANEL, h)

    def fill(self, x, y, w, h, color):
        mujoco.mjr_rectangle(self.rect(x, y, w, h), *color)

    def text(self, x, y, w, h, text):
        mujoco.mjr_overlay(
            mujoco.mjtFont.mjFONT_NORMAL,
            mujoco.mjtGridPos.mjGRID_TOPLEFT,
            self.rect(x, y, w, h),
            text,
            "",
            self.context,
        )

    def controls(self):
        """Logical window coordinates shared by hit-testing and rendering."""
        w, h, _, _ = self.dimensions()
        x = w - self.PANEL + 14
        buttons = []
        for row, items in enumerate(
            (
                ("Pause [Space]" if self.editor.simulating else "Run grasp [Space]", "Reset [R]"),
                ("Save [S]", "Load [L]"),
                ("Open fingers", "Close fingers"),
            )
        ):
            for column, label in enumerate(items):
                buttons.append((label, (x + column * 178, 70 + row * 35, 168, 28), row * 2 + column))
        sliders = []
        rpy = np.degrees(quat_rpy(self.editor.quaternion))
        values = [*self.editor.position, *rpy, *np.degrees(self.editor.targets)]
        names = ["Hand X (m)", "Hand Y (m)", "Hand Z (m)", "Roll (deg)", "Pitch (deg)", "Yaw (deg)"]
        names += [
            n.removeprefix(self.editor.side + "_").replace("_joint", "").replace("_", " ")
            for n in self.editor.joint_names
        ]
        limits = [(-0.4, 0.4), (-0.4, 0.4), (0.02, 0.5), (-180, 180), (-89.9, 89.9), (-180, 180)]
        limits += list(np.degrees(self.editor.limits))
        available = h - 300
        self.scroll = float(np.clip(self.scroll, 0, max(0, len(values) * 39 - available)))
        for i, (name, value, bounds) in enumerate(zip(names, values, limits)):
            y = 190 + i * 39 - self.scroll
            if y >= 183 and y + 36 < h - 106:
                sliders.append((name, value, bounds, (x, y, self.PANEL - 28, 36), i))
        return buttons, sliders

    @staticmethod
    def inside(x, y, rect):
        rx, ry, rw, rh = rect
        return rx <= x <= rx + rw and ry <= y <= ry + rh

    def set_slider(self, index, x):
        if self.editor.simulating:
            self.status = "Pause before adjusting the hand"
            return
        w, _, _, _ = self.dimensions()
        left = w - self.PANEL + 20
        alpha = np.clip((x - left) / (self.PANEL - 40), 0, 1)
        if index < 3:
            low, high = ((-0.4, 0.4), (-0.4, 0.4), (0.02, 0.5))[index]
            self.editor.position[index] = low + alpha * (high - low)
        elif index < 6:
            rpy = quat_rpy(self.editor.quaternion)
            # Freeze the other Euler components at mouse-down, including at +/-180.
            if self.drag and "rpy" in self.drag:
                rpy = self.drag["rpy"].copy()
            bound = 89.9 if index == 4 else 180
            rpy[index - 3] = np.radians(-bound + alpha * 2 * bound)
            self.editor.quaternion[:] = rpy_quat(rpy)
        else:
            i = index - 6
            low, high = self.editor.limits[i]
            self.editor.set_joint(i, low + alpha * (high - low))
            return
        self.editor.refresh()

    def action(self, index):
        try:
            if index == 0:
                self.drag = None
                if self.editor.simulating:
                    self.editor.set_simulating(False)
                    self.status = "Paused - prepared hand / block pose restored"
                else:
                    self.editor.save(self.pose_path)
                    self.editor.start_grasp_test()
                    self.status = "PD close +0.1 rad (thumb yaw held), then lift 10 cm"
            elif index == 1:
                self.editor.reset()
                self.status = "Reset scene"
            elif index == 2:
                self.editor.save(self.pose_path)
                self.status = f"Saved: {self.pose_path.name}"
                print(f"Saved {self.pose_path.resolve()}")
            elif index == 3:
                self.editor.load(self.pose_path)
                self.status = f"Loaded: {self.pose_path.name}"
            else:
                if self.editor.simulating:
                    raise ValueError("Pause before adjusting the fingers")
                self.editor.targets[:] = (
                    np.clip(0, self.editor.limits[:, 0], self.editor.limits[:, 1])
                    if index == 4
                    else self.editor.limits[:, 1]
                )
                self.editor.refresh()
                self.status = "Fingers open" if index == 4 else "Fingers closed (joint limits)"
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.status = str(error)
            print(f"Action failed: {error}")

    def camera_basis(self):
        camera = self.scene.camera[0]
        forward = np.array(camera.forward, dtype=float)
        forward /= np.linalg.norm(forward)
        up = np.array(camera.up, dtype=float)
        up /= np.linalg.norm(up)
        right = np.cross(forward, up)
        return forward, up, right

    def move_camera(self, action, dx, dy):
        # New MuJoCo bindings omit the scene argument; older supported versions
        # require it. Keep both camera drags and wheel zoom on the same path.
        try:
            mujoco.mjv_moveCamera(self.editor.model, action, dx, dy, self.camera)
        except TypeError:
            mujoco.mjv_moveCamera(self.editor.model, action, dx, dy, self.scene, self.camera)

    def mouse_button(self, window, button, action, mods):
        if action == glfw.RELEASE:
            self.drag = None
            return
        if action != glfw.PRESS:
            return
        x, y = glfw.get_cursor_pos(window)
        w, h, _, _ = self.dimensions()
        if x >= w - self.PANEL:
            if button != glfw.MOUSE_BUTTON_LEFT:
                return
            buttons, sliders = self.controls()
            for _, rect, index in buttons:
                if self.inside(x, y, rect):
                    self.action(index)
                    return
            for _, _, _, rect, index in sliders:
                if self.inside(x, y, rect):
                    self.drag = {"kind": "slider", "index": index, "rpy": quat_rpy(self.editor.quaternion)}
                    self.set_slider(index, x)
                    return
            return
        self.drag = {"kind": "camera", "button": button, "last": (x, y)}
        if button != glfw.MOUSE_BUTTON_LEFT:
            return
        point = np.zeros(3)
        geom, flex, skin = (
            np.array([-1], dtype=np.int32),
            np.array([-1], dtype=np.int32),
            np.array([-1], dtype=np.int32),
        )
        body = mujoco.mjv_select(
            self.editor.model,
            self.editor.data,
            self.option,
            (w - self.PANEL) / h,
            x / (w - self.PANEL),
            1 - y / h,
            self.scene,
            point,
            geom,
            flex,
            skin,
        )
        if body != self.editor.hand_id and not self.editor.finger_chain(body):
            self.selected = "none"
            return
        self.selected = self.editor.model.body(body).name
        if self.editor.simulating:
            self.status = "Pause before adjusting the hand"
            self.drag = None
            return
        forward, up, right = self.camera_basis()
        meters_per_pixel = (
            2
            * np.tan(np.radians(self.editor.model.vis.global_.fovy) / 2)
            * max(0.05, np.dot(point - self.scene.camera[0].pos, forward))
            / h
        )
        rotation = bool(mods & glfw.MOD_SHIFT)
        is_finger = bool(self.editor.finger_chain(body)) and not rotation
        self.drag = {
            "kind": "finger" if is_finger else ("rotate" if rotation else "hand"),
            "start": (x, y),
            "body": body,
            "point": point.copy(),
            "local": self.editor.data.xmat[body].reshape(3, 3).T @ (point - self.editor.data.xpos[body]),
            "position": self.editor.position.copy(),
            "quaternion": self.editor.quaternion.copy(),
            "up": up,
            "right": right,
            "scale": meters_per_pixel,
        }

    def mouse_move(self, window, x, y):
        if not self.drag:
            return
        drag = self.drag
        if self.editor.simulating and drag["kind"] != "camera":
            self.drag = None
            return
        if drag["kind"] == "slider":
            self.set_slider(drag["index"], x)
            return
        if drag["kind"] == "camera":
            lastx, lasty = drag["last"]
            _, h, _, _ = self.dimensions()
            move = (
                mujoco.mjtMouse.mjMOUSE_MOVE_V
                if drag["button"] == glfw.MOUSE_BUTTON_MIDDLE
                else mujoco.mjtMouse.mjMOUSE_ROTATE_V
            )
            self.move_camera(move, (x - lastx) / h, (y - lasty) / h)
            drag["last"] = (x, y)
            return
        dx, dy = x - drag["start"][0], y - drag["start"][1]
        shift = drag["scale"] * (dx * drag["right"] - dy * drag["up"])
        if drag["kind"] == "hand":
            self.editor.position[:] = drag["position"] + shift
        elif drag["kind"] == "rotate":
            vector = (dx * drag["up"] + dy * drag["right"]) * 0.008
            angle = np.linalg.norm(vector)
            delta = np.array([1.0, 0, 0, 0])
            if angle > 1e-10:
                mujoco.mju_axisAngle2Quat(delta, vector / angle, angle)
            mujoco.mju_mulQuat(self.editor.quaternion, delta, drag["quaternion"])
        else:
            self.editor.drag_finger(drag["body"], drag["local"], drag["point"] + shift)
            return
        self.editor.refresh()

    def mouse_scroll(self, window, dx, dy):
        x, _ = glfw.get_cursor_pos(window)
        w, _, _, _ = self.dimensions()
        if x >= w - self.PANEL:
            self.scroll -= dy * 35
        else:
            self.move_camera(mujoco.mjtMouse.mjMOUSE_ZOOM, 0, dy * 0.05)

    def key(self, window, key, scancode, action, mods):
        if action != glfw.PRESS:
            return
        actions = {glfw.KEY_SPACE: 0, glfw.KEY_R: 1, glfw.KEY_S: 2, glfw.KEY_L: 3, glfw.KEY_O: 4, glfw.KEY_C: 5}
        if key in actions:
            self.action(actions[key])
        elif key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key == glfw.KEY_V:
            flag = mujoco.mjtVisFlag.mjVIS_CONTACTPOINT
            self.option.flags[flag] = not self.option.flags[flag]

    def draw(self):
        self.update_font()
        w, h, _, _ = self.dimensions()
        mujoco.mjv_updateScene(
            self.editor.model, self.editor.data, self.option, None, self.camera, mujoco.mjtCatBit.mjCAT_ALL, self.scene
        )
        mujoco.mjr_render(self.scene_rect(), self.scene, self.context)
        contacts = self.editor.contacts()
        penetration = max([0.0, *[-c["distance_m"] * 1000 for c in contacts]])
        mode = f"RUN / {self.editor.grasp_phase.upper()}" if self.editor.simulating else "PAUSED / POSE EDIT"
        info = (
            f"{mode} | hand-block contacts: {len(contacts)}"
            f" | penetration: {penetration:.1f} mm\nSelected: {self.selected}\n{self.status}"
        )
        result = self.editor.grasp_result
        if result is not None:
            info += (
                f"\nLast grasp: {'PASS' if result['success'] else 'FAIL'} | block lift: "
                f"{result['block_lift_m'] * 100:.1f} cm | stable hold: {result['stable_hold_s']:.2f} s"
            )
        self.text(10, 8, w - self.PANEL - 20, 95, info)
        self.text(
            10,
            h - 87,
            w - self.PANEL - 20,
            85,
            "Drag palm: translate | Shift+drag hand: rotate\nDrag finger: bend (IK, edit mode)\n"
            "Right drag: orbit | Middle drag: pan | Wheel: zoom\nV: contacts | Esc: exit",
        )
        x = w - self.PANEL
        self.fill(x, 0, self.PANEL, h, (0.10, 0.13, 0.18, 1))
        self.text(
            x + 10,
            8,
            self.PANEL - 20,
            60,
            f"H1_2 / {self.editor.side.upper()} HAND\nBlock: 100 x 50 x 50 mm / 100 g\n"
            f"Render: 50 Hz / Physics: {1 / self.editor.model.opt.timestep:.0f} Hz",
        )
        buttons, sliders = self.controls()
        for label, (rx, ry, rw, rh), _ in buttons:
            self.fill(rx, ry, rw, rh, (0.20, 0.29, 0.40, 1))
            self.text(rx + 4, ry, rw - 8, rh, label)
        title = "RUNNING - pause to edit" if self.editor.simulating else "POSE / 6 ACTIVE JOINTS    (wheel to scroll)"
        self.text(x + 10, 171, self.PANEL - 20, 20, title)
        for name, value, bounds, (rx, ry, rw, rh), index in sliders:
            precision = 3 if index < 3 else 1
            self.text(rx, ry, rw, 23, f"{name}: {value:.{precision}f}")
            low, high = bounds
            alpha = float(np.clip((value - low) / (high - low), 0, 1))
            self.fill(rx + 6, ry + 27, rw - 12, 4, (0.30, 0.36, 0.44, 1))
            self.fill(rx + 6, ry + 27, max(1, (rw - 12) * alpha), 4, (0.20, 0.68, 0.92, 1))
            self.fill(rx + 2 + (rw - 12) * alpha, ry + 23, 8, 12, (0.80, 0.91, 1, 1))
        self.fill(x, h - 104, self.PANEL, 104, (0.08, 0.10, 0.15, 1))
        self.text(
            x + 10,
            h - 100,
            self.PANEL - 20,
            98,
            "6 active joints / 6 coupled followers\nPaused: edit pose / fingers\nRun: PD close, lift, hold\n"
            f"Pose: {self.pose_path.name}",
        )

    def run(self, frames=None):
        count = 0
        try:
            while not glfw.window_should_close(self.window):
                start = time.monotonic()
                glfw.poll_events()
                self.editor.tick(self.FRAME_DT)
                self.draw()
                count += 1
                glfw.swap_buffers(self.window)
                if frames and count >= frames:
                    break
                time.sleep(max(0, self.FRAME_DT - (time.monotonic() - start)))
        finally:
            try:
                self.editor.save(self.pose_path)
            except OSError as error:
                print(f"Could not save prepared pose: {error}")
            self.context.free()
            glfw.destroy_window(self.window)
            glfw.terminate()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hand", choices=("left", "right"), default="right")
    parser.add_argument("--pose", type=Path, help="JSON save/load path (default: grasp_poses/ftp_<hand>.json)")
    parser.add_argument("--load", type=Path, help="Load a saved pose at startup")
    parser.add_argument("--headless", action="store_true", help="Validate model/physics without a window")
    parser.add_argument("--grasp-test", action="store_true", help="Start the PD close/lift test at startup")
    parser.add_argument("--frames", type=int, help="Exit after N frames at 50 Hz (10 physics steps per frame)")
    args = parser.parse_args()
    if args.frames is not None and args.frames < 1:
        parser.error("--frames must be positive")
    editor = GraspEditor(args.hand)
    pose = args.pose or args.load or ROOT / f"grasp_poses/ftp_{args.hand}.json"
    if args.load or pose.is_file():
        editor.load(args.load or pose)
    if args.grasp_test:
        editor.save(pose)
        editor.start_grasp_test()
    if args.headless:
        if not editor.simulating:
            editor.set_simulating(True)
        for _ in range(args.frames or (250 if args.grasp_test else 100)):
            editor.tick(Window.FRAME_DT)
        if not np.all(np.isfinite(editor.data.qpos)) or any(w.number for w in editor.data.warning):
            raise RuntimeError("Physics validation failed: non-finite state or MuJoCo warning")
        print(
            f"OK: {args.hand} hand, {editor.model.nu} active / {len(editor.all_joint_names)} total joints, "
            f"block 0.10 x 0.05 x 0.05 m, "
            f"simulation time {editor.data.time:.3f}s, block z={editor.data.xpos[editor.block_id, 2]:.5f}m"
        )
        if args.grasp_test:
            print(json.dumps({"phase": editor.grasp_phase, "grasp_test": editor.grasp_result}, indent=2))
    else:
        Window(editor, pose).run(args.frames)


if __name__ == "__main__":
    main()

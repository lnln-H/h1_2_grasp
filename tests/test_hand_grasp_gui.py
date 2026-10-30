"""Opt-in desktop integration smoke: HAND_GRASP_GUI_TEST=1 uv run python -m unittest discover -s tests -v."""

import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import glfw
import mujoco
import numpy as np

from hand_grasp import GraspEditor
from hand_grasp_editor import Window


@unittest.skipUnless(os.environ.get("HAND_GRASP_GUI_TEST") == "1", "requires a graphical desktop")
class DesktopTests(unittest.TestCase):
    def test_picking_drags_sliders_and_save_load(self):
        with tempfile.TemporaryDirectory() as folder:
            editor = GraspEditor()
            editor.data.ctrl[:] = 0.45
            editor.refresh()
            window = Window(editor, Path(folder) / "pose.json")
            try:
                window.draw()
                glfw.swap_buffers(window.window)
                glfw.poll_events()
                width, height, _, _ = window.dimensions()

                # Exercise actual font re-uploading as if the window moved
                # Retina -> standard DPI -> fractional DPI -> current monitor.
                for dpi in (2, 1, 1.5):
                    with patch.object(window, "dimensions", return_value=(width, height, dpi, dpi)):
                        window.update_font()
                        self.assertEqual(window.context.fontScale, 100 * dpi)
                window.update_font()

                def find_pixel(predicate):
                    geom = np.array([-1], dtype=np.int32)
                    flex, skin = geom.copy(), geom.copy()
                    point = np.zeros(3)
                    for y in range(100, height - 90, 9):
                        for x in range(25, width - window.PANEL - 25, 9):
                            body = mujoco.mjv_select(editor.model, editor.data, window.option,
                                                    (width - window.PANEL) / height,
                                                    x / (width - window.PANEL), 1 - y / height,
                                                    window.scene, point, geom, flex, skin)
                            if predicate(body):
                                return x, y
                    self.fail("Visible selectable hand geometry not found")

                def drag_at(x, y, dx, dy, mods=0, button=glfw.MOUSE_BUTTON_LEFT):
                    # Feed deterministic cursor events while using the real rendered
                    # scene and picker; do not warp the user's physical mouse.
                    with patch.object(glfw, "get_cursor_pos", return_value=(x, y)):
                        window.mouse_button(window.window, button, glfw.PRESS, mods)
                    self.assertIsNotNone(window.drag, (x, y, window.dimensions(), window.status, editor.simulating))
                    window.mouse_move(window.window, x + dx, y + dy)
                    window.mouse_button(window.window, button, glfw.RELEASE, mods)

                # These picks must route to camera movement, leaving the hand and
                # block untouched. Exercise the actual MuJoCo camera API too.
                before_qpos = editor.data.qpos.copy()
                before_hand = editor.position.copy()
                for name, predicate in (("floor", lambda body: body == 0),
                                         ("block", lambda body: body == editor.block_id),
                                         ("background", lambda body: body == -1)):
                    with self.subTest(camera_drag=name):
                        window.draw()
                        x, y = find_pixel(predicate)
                        before = window.camera.azimuth
                        drag_at(x, y, 18, 12)
                        self.assertNotEqual(window.camera.azimuth, before)
                for button in (glfw.MOUSE_BUTTON_RIGHT, glfw.MOUSE_BUTTON_MIDDLE):
                    with self.subTest(camera_button=button):
                        before = np.r_[window.camera.azimuth, window.camera.elevation, window.camera.lookat].copy()
                        drag_at(100, 100, 18, 12, button=button)
                        after = np.r_[window.camera.azimuth, window.camera.elevation, window.camera.lookat]
                        self.assertGreater(np.linalg.norm(after - before), 1e-6)
                before = window.camera.distance
                with patch.object(glfw, "get_cursor_pos", return_value=(100, 100)):
                    window.mouse_scroll(window.window, 0, 1)
                self.assertLess(window.camera.distance, before)
                np.testing.assert_array_equal(editor.data.qpos, before_qpos)
                np.testing.assert_array_equal(editor.position, before_hand)
                window.draw()

                x, y = find_pixel(lambda body: bool(editor.finger_chain(body)))
                before = editor.data.ctrl.copy()
                drag_at(x, y, 25, 15)
                self.assertGreater(np.linalg.norm(editor.data.ctrl - before), 1e-5)
                window.draw()
                x, y = find_pixel(lambda body: body == editor.hand_id)
                before = editor.position.copy()
                drag_at(x, y, 18, -12)
                self.assertGreater(np.linalg.norm(editor.position - before), 0.001)
                window.draw()
                x, y = find_pixel(lambda body: body == editor.hand_id)
                before = editor.quaternion.copy()
                drag_at(x, y, 15, 10, glfw.MOD_SHIFT)
                self.assertGreater(np.linalg.norm(editor.quaternion - before), 0.01)
                self.assertAlmostEqual(np.linalg.norm(editor.quaternion), 1.0, places=10)

                # Use the actual panel hit test for the X slider.
                _, sliders = window.controls()
                _, _, _, (x, y, width, _), _ = sliders[0]
                drag_at(x + 30, y + 27, width * 0.6, 0)
                self.assertGreater(editor.position[0], 0)
                expected = editor.data.qpos.copy()
                window.key(window.window, glfw.KEY_S, 0, glfw.PRESS, 0)
                self.assertTrue(window.pose_path.is_file())
                window.key(window.window, glfw.KEY_R, 0, glfw.PRESS, 0)
                window.key(window.window, glfw.KEY_L, 0, glfw.PRESS, 0)
                np.testing.assert_allclose(editor.data.qpos, expected)
                window.key(window.window, glfw.KEY_SPACE, 0, glfw.PRESS, 0)
                editor.tick(0.1)
                self.assertTrue(editor.simulating)
                self.assertFalse(any(w.number for w in editor.data.warning))
            finally:
                window.context.free()
                glfw.destroy_window(window.window)
                glfw.terminate()


if __name__ == "__main__":
    unittest.main()

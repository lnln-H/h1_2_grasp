"""Camera event regression checks that do not need a graphical desktop."""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

import glfw
import mujoco
import numpy as np

from hand_grasp import GraspEditor
from hand_grasp_editor import Window


class CameraTests(unittest.TestCase):
    def setUp(self):
        self.window = Window.__new__(Window)
        self.window.editor = GraspEditor()
        self.window.camera = mujoco.MjvCamera()
        self.window.camera.distance = 0.6
        self.window.scene = mujoco.MjvScene(self.window.editor.model, maxgeom=100)
        self.window.dimensions = lambda: (1200, 800, 1, 1)
        self.window.scroll = 0

    def test_orbit_pan_and_zoom_use_real_camera_api(self):
        window = self.window
        for button in (glfw.MOUSE_BUTTON_LEFT, glfw.MOUSE_BUTTON_RIGHT):
            window.drag = {"kind": "camera", "button": button, "last": (100, 100)}
            before = window.camera.azimuth
            window.mouse_move(None, 120, 110)
            self.assertNotEqual(window.camera.azimuth, before)
        window.drag = {"kind": "camera", "button": glfw.MOUSE_BUTTON_MIDDLE, "last": (100, 100)}
        before = window.camera.lookat.copy()
        window.mouse_move(None, 120, 110)
        self.assertGreater(np.linalg.norm(window.camera.lookat - before), 0)
        before = window.camera.distance
        with patch.object(glfw, "get_cursor_pos", return_value=(100, 100)):
            window.mouse_scroll(None, 0, 1)
        self.assertLess(window.camera.distance, before)
        before = window.camera.distance
        with patch.object(glfw, "get_cursor_pos", return_value=(1100, 100)):
            window.mouse_scroll(None, 0, -1)
        self.assertEqual(window.scroll, 35)
        self.assertEqual(window.camera.distance, before)

    def test_legacy_six_argument_camera_binding(self):
        # A strict legacy signature rejects five arguments before executing.
        calls = []

        def legacy(model, action, dx, dy, scene, camera):
            calls.append(SimpleNamespace(model=model, scene=scene, camera=camera))

        with patch.object(mujoco, "mjv_moveCamera", new=legacy):
            self.window.move_camera(mujoco.mjtMouse.mjMOUSE_ROTATE_V, 0.02, 0.01)
        self.assertEqual(len(calls), 1)
        self.assertIs(calls[0].scene, self.window.scene)
        self.assertIs(calls[0].camera, self.window.camera)


if __name__ == "__main__":
    unittest.main()

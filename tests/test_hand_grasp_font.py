"""Monitor changes must update MuJoCo's framebuffer-sized overlay font."""

from types import SimpleNamespace
import unittest
from unittest.mock import patch

from hand_grasp_editor import Window


class FontTests(unittest.TestCase):
    def test_monitor_scale_changes_and_fractional_dpi(self):
        window = Window.__new__(Window)
        window.context = SimpleNamespace(fontScale=100)
        changed = []

        def change_font(scale, context):
            changed.append(scale)
            context.fontScale = scale

        with patch("hand_grasp_editor.mujoco.mjr_changeFont", side_effect=change_font):
            for dpi in (2, 1, 1.5, 1.5, 2):
                window.dimensions = lambda: (1200, 800, dpi, dpi)
                window.update_font()
                self.assertEqual(window.context.fontScale, 100 * dpi)
        self.assertEqual(changed, [200, 100, 150, 200])


if __name__ == "__main__":
    unittest.main()

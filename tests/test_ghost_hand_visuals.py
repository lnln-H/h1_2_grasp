import tempfile
import unittest
import mujoco
from h1_2_wbc.configuration import load_config
from h1_2_wbc.model_builders.scene import build_scene
from scripts.visualize_fixed_ik_ghost import visual_mesh_ids

class GhostHandVisualTests(unittest.TestCase):
    def test_hand_mesh_uses_mujoco_render_id(self):
        cfg = load_config(config_name='paperbox_upper_body_foundationpose', overrides=['simulation.robot.floating_base=false', 'controller.standing.enabled=false'])
        with tempfile.TemporaryDirectory() as directory:
            path, _ = build_scene(cfg, directory)
            model = mujoco.MjModel.from_xml_path(str(path))
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)
            geom = model.geom('right_base_link_visual_0').id
            mapped = visual_mesh_ids(model, data, [geom])
            scene = mujoco.MjvScene(model, maxgeom=10000)
            mujoco.mjv_updateScene(model, data, mujoco.MjvOption(), None, mujoco.MjvCamera(), mujoco.mjtCatBit.mjCAT_ALL, scene)
            rendered = next(scene.geoms[i] for i in range(scene.ngeom) if scene.geoms[i].objtype == mujoco.mjtObj.mjOBJ_GEOM and scene.geoms[i].objid == geom)
            self.assertEqual(mapped[geom], rendered.dataid)
            self.assertNotEqual(mapped[geom], int(model.geom_dataid[geom]))

if __name__ == '__main__':
    unittest.main()

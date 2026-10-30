"""The complete humanoid and grasp editor must use identical hand submodels."""

from pathlib import Path
import unittest

import mujoco
import numpy as np

from hand_grasp import ROOT


class H12ModelTests(unittest.TestCase):
    def test_complete_model_reuses_both_hands(self):
        model = mujoco.MjModel.from_xml_path(str(ROOT / "assets/h1_2/h1_2.xml"))
        body = mujoco.MjModel.from_xml_path(str(ROOT / "assets/h1_2/split/h1_2_without_hands.xml"))
        self.assertEqual(model.nq, 58)  # 7 floating base + 27 body + 24 hand coordinates
        self.assertEqual(model.nu, 39)  # 27 body + 6 active joints per hand
        self.assertEqual(model.neq, 12)
        expected_mass = float(body.body_mass.sum())
        for side, prefix in (("left", "L"), ("right", "R")):
            hand = mujoco.MjModel.from_xml_path(str(ROOT / f"assets/h1_2/split/{side}_hand.xml"))
            expected_mass += float(hand.body_mass.sum())
            for joint in range(hand.njnt):
                full_id = model.joint(hand.joint(joint).name).id
                np.testing.assert_allclose(model.jnt_range[full_id], hand.jnt_range[joint])
            for actuator in range(hand.nu):
                full_id = model.actuator(hand.actuator(actuator).name).id
                np.testing.assert_allclose(model.actuator_gainprm[full_id], hand.actuator_gainprm[actuator])
                np.testing.assert_allclose(model.actuator_biasprm[full_id], hand.actuator_biasprm[actuator])
                np.testing.assert_allclose(model.actuator_ctrlrange[full_id], hand.actuator_ctrlrange[actuator])
            followers = {model.joint(int(model.eq_obj1id[e])).name for e in range(model.neq)}
            active = {model.joint(int(j)).name for j in model.actuator_trnid[:, 0]}
            self.assertTrue(followers.isdisjoint(active))
            self.assertEqual(len([n for n in active if n.startswith(prefix + "_")]), 6)
        self.assertAlmostEqual(float(model.body_mass.sum()), expected_mass, places=8)
        for name in ("floating_base_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint"):
            self.assertGreaterEqual(model.joint(name).id, 0)

    def test_complete_robot_transmission_dynamics(self):
        model = mujoco.MjModel.from_xml_path(str(ROOT / "assets/h1_2/h1_2.xml"))
        data = mujoco.MjData(model)
        # Isolate transmission dynamics from falling and whole-body collisions.
        model.opt.gravity[:] = 0
        model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
        for actuator in range(model.nu):
            if model.actuator(actuator).name.startswith(("L_", "R_")):
                data.ctrl[actuator] = 0.3
        for _ in range(1000):
            mujoco.mj_step(model, data)
            for eq in range(model.neq):
                slave, master = model.eq_obj1id[eq], model.eq_obj2id[eq]
                error = (data.qpos[model.jnt_qposadr[slave]]
                         - model.eq_data[eq, 1] * data.qpos[model.jnt_qposadr[master]] - model.eq_data[eq, 0])
                self.assertLess(abs(error), 0.003)
        self.assertTrue(np.all(np.isfinite(data.qpos)))
        self.assertFalse(any(w.number for w in data.warning))

    def test_default_scene_loads_from_relative_and_absolute_paths(self):
        absolute = ROOT / "assets/h1_2/scene.xml"
        relative = Path("assets/h1_2/scene.xml")
        for path in (absolute, relative):
            model = mujoco.MjModel.from_xml_path(str(path))
            self.assertEqual(model.nu, 39)
            self.assertEqual(model.neq, 12)


if __name__ == "__main__":
    unittest.main()

"""Run with: uv run python -m unittest discover -s tests -v."""

from pathlib import Path
import json
import tempfile
import unittest
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from hand_grasp import GraspEditor, ROOT, quat_matrix, quat_rpy, rpy_quat


class SplitTests(unittest.TestCase):
    def test_all_descriptions_compile(self):
        for path in (ROOT / "assets/h1_2/split").iterdir():
            if path.suffix not in (".urdf", ".xml"):
                continue
            with self.subTest(path=path.name):
                model = mujoco.MjModel.from_xml_path(str(path))
                names = [model.joint(j).name for j in range(model.njnt)]
                if "without_hands" in path.name:
                    self.assertFalse(any(n.startswith(("L_", "R_")) for n in names))
                    self.assertEqual(sum(n != "floating_base_joint" for n in names), 27)
                else:
                    self.assertEqual(model.nq, 12)
                    if path.suffix == ".xml":
                        self.assertEqual(model.nu, 6)
                        self.assertEqual(model.neq, 6)

    def test_split_preserves_upstream_hand_kinematics(self):
        source_path = ROOT / "assets/h1_2/h1_2.xml"
        original = mujoco.MjModel.from_xml_path(str(source_path))
        data = mujoco.MjData(original)
        rng = np.random.default_rng(4)
        urdf = ET.parse(ROOT / "assets/h1_2/h1_2.urdf").getroot()
        for side, prefix in (("right", "R"), ("left", "L")):
            hand = mujoco.MjModel.from_xml_path(str(ROOT / f"assets/h1_2/split/{side}_hand.xml"))
            hd = mujoco.MjData(hand)
            root = hand.body(f"{prefix}_hand_base_link").id
            wrist_name = f"{side}_wrist_yaw_link"
            mount = urdf.find(f"joint[@name='{prefix}_base_link_joint']/origin")
            mount_pos = np.fromstring(mount.get("xyz"), sep=" ")
            mount_quat = rpy_quat(np.fromstring(mount.get("rpy"), sep=" "))
            for _ in range(4):
                for j in range(hand.njnt):
                    angle = rng.uniform(*hand.jnt_range[j])
                    hd.qpos[hand.jnt_qposadr[j]] = angle
                    data.qpos[original.joint(hand.joint(j).name).qposadr] = angle
                # Also vary the wrist pose to detect a mistaken parent transform.
                for name in (f"{side}_elbow_pitch_joint", f"{side}_wrist_yaw_joint"):
                    data.qpos[original.joint(name).qposadr] = 0.3
                mujoco.mj_forward(original, data)
                wrist = original.body(wrist_name).id
                hand.body_pos[root] = data.xpos[wrist] + data.xmat[wrist].reshape(3, 3) @ mount_pos
                mujoco.mju_mulQuat(hand.body_quat[root], data.xquat[wrist], mount_quat)
                mujoco.mj_forward(hand, hd)
                for body in range(1, hand.nbody):
                    if body == root:
                        continue
                    source_body = original.body(hand.body(body).name).id
                    np.testing.assert_allclose(hd.xpos[body], data.xpos[source_body], atol=1e-7)
                    np.testing.assert_allclose(hd.xmat[body], data.xmat[source_body], atol=1e-7)


class EditorTests(unittest.TestCase):
    def test_scene_dimensions_physics_and_limits(self):
        for side in ("right", "left"):
            with self.subTest(side=side):
                editor = GraspEditor(side)
                np.testing.assert_allclose(editor.model.geom("block_geom").size * 2, [0.1, 0.05, 0.05])
                self.assertEqual(editor.model.nu, 6)
                for i in range(editor.model.nu):
                    editor.set_joint(i, 100)
                np.testing.assert_allclose(editor.data.qpos[editor.qadr], editor.limits[:, 1])
                editor.reset()
                editor.set_simulating(True)
                for _ in range(120):
                    editor.tick(1 / 60)
                self.assertAlmostEqual(editor.data.time, 2.0, places=8)
                self.assertAlmostEqual(editor.data.xpos[editor.block_id, 2], 0.025, delta=0.001)
                self.assertTrue(np.all(np.isfinite(editor.data.qpos)))
                self.assertFalse(any(w.number for w in editor.data.warning))

    def test_finger_ik_moves_only_selected_chain(self):
        for side in ("right", "left"):
            for finger, link in (("index", "intermediate"), ("thumb", "distal")):
                with self.subTest(side=side, finger=finger):
                    editor = GraspEditor(side)
                    body = editor.model.body(f"{editor.prefix}_{finger}_{link}").id
                    chain = editor.finger_chain(body)
                    start_angles = np.full(len(chain), 0.2)
                    target_angles = np.array([0.35, 0.4]) if finger == "thumb" else np.array([0.9])
                    local = np.array([0., -0.025 if side == "left" else 0.025, -0.005])
                    editor.data.ctrl[chain] = target_angles
                    editor.refresh()
                    target = editor.data.xpos[body] + editor.data.xmat[body].reshape(3, 3) @ local
                    editor.data.ctrl[chain] = start_angles
                    editor.refresh()
                    before = editor.data.qpos.copy()
                    start = editor.data.xpos[body] + editor.data.xmat[body].reshape(3, 3) @ local
                    editor.drag_finger(body, local, target)
                    end = editor.data.xpos[body] + editor.data.xmat[body].reshape(3, 3) @ local
                    self.assertLess(np.linalg.norm(end - target), np.linalg.norm(start - target) * 0.2)
                    other = np.ones(editor.model.nq, dtype=bool)
                    moved_dofs = np.flatnonzero(np.any(editor.coupling[:, chain] != 0, axis=1))
                    for jid in editor.all_joint_ids:
                        if editor.model.jnt_dofadr[jid] in moved_dofs:
                            other[editor.model.jnt_qposadr[jid]] = False
                    np.testing.assert_array_equal(editor.data.qpos[other], before[other])

    def test_urdf_transmissions_and_effective_limits(self):
        urdf = ET.parse(ROOT / "assets/h1_2/h1_2.urdf").getroot()
        for side in ("right", "left"):
            editor = GraspEditor(side)
            expected = {j.get("name"): j.find("mimic") for j in urdf.findall("joint")
                        if j.get("name", "").startswith(editor.prefix + "_") and j.find("mimic") is not None}
            self.assertEqual(len(expected), 6)
            self.assertTrue(set(expected).isdisjoint(editor.joint_names))
            for slave, master, ratio, offset in editor.mimics:
                mimic = expected[editor.model.joint(slave).name]
                self.assertEqual(editor.model.joint(master).name, mimic.get("joint"))
                self.assertEqual(ratio, float(mimic.get("multiplier")))
                self.assertEqual(offset, float(mimic.get("offset")))
            thumb = editor.joint_names.index(f"{editor.prefix}_thumb_proximal_pitch_joint")
            np.testing.assert_allclose(editor.limits[thumb], [0, 0.5])
            for fraction in (0., 0.3, 1.):
                editor.data.ctrl[:] = editor.limits[:, 0] + fraction * np.diff(editor.limits, axis=1).ravel()
                editor.refresh()
                for slave, master, ratio, offset in editor.mimics:
                    q = editor.data.qpos[editor.model.jnt_qposadr[slave]]
                    self.assertAlmostEqual(q, ratio * editor.data.qpos[editor.model.jnt_qposadr[master]] + offset)
                    self.assertGreaterEqual(q, editor.model.jnt_range[slave, 0] - 1e-12)
                    self.assertLessEqual(q, editor.model.jnt_range[slave, 1] + 1e-12)

    def test_transmissions_hold_during_physics(self):
        for side in ("right", "left"):
            editor = GraspEditor(side)
            editor.set_simulating(True)
            # Both closing and opening must move followers through equality constraints.
            for fraction in (0.7, 0.2):
                editor.data.ctrl[:] = fraction * editor.limits[:, 1]
                for _ in range(90):
                    editor.tick(1 / 60)
                    for slave, master, ratio, offset in editor.mimics:
                        residual = (editor.data.qpos[editor.model.jnt_qposadr[slave]]
                                    - ratio * editor.data.qpos[editor.model.jnt_qposadr[master]] - offset)
                        self.assertLess(abs(residual), 0.002)
                np.testing.assert_allclose(editor.data.qpos[editor.qadr], editor.data.ctrl, atol=0.02)
            self.assertFalse(any(w.number for w in editor.data.warning))
            editor.set_simulating(False)
            for slave, master, ratio, offset in editor.mimics:
                self.assertAlmostEqual(editor.data.qpos[editor.model.jnt_qposadr[slave]],
                                       ratio * editor.data.qpos[editor.model.jnt_qposadr[master]] + offset)

    def test_coupled_jacobian_matches_finite_difference(self):
        for side in ("right", "left"):
            editor = GraspEditor(side)
            editor.data.ctrl[:] = 0.3
            editor.refresh()
            for finger, link in (("index", "intermediate"), ("thumb", "distal")):
                body = editor.model.body(f"{editor.prefix}_{finger}_{link}").id
                local = np.array([0.01, 0.01, 0])

                def point():
                    return editor.data.xpos[body] + editor.data.xmat[body].reshape(3, 3) @ local

                jac = np.zeros((3, editor.model.nv))
                mujoco.mj_jac(editor.model, editor.data, jac, None, point(), body)
                coupled = jac @ editor.coupling
                for i in editor.finger_chain(body):
                    editor.data.ctrl[i] -= 1e-6
                    editor.refresh()
                    minus = point().copy()
                    editor.data.ctrl[i] += 2e-6
                    editor.refresh()
                    numeric = (point() - minus) / 2e-6
                    np.testing.assert_allclose(coupled[:, i], numeric, atol=1e-8)
                    editor.data.ctrl[i] -= 1e-6
                    editor.refresh()

    def test_legacy_pose_rebuilds_passive_angles(self):
        for side in ("right", "left"):
            editor = GraspEditor(side)
            pose = editor.pose()
            pose["version"] = 1
            pose["joints"] = dict.fromkeys(editor.all_joint_names, 0.9)
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / "legacy.json"
                path.write_text(json.dumps(pose))
                editor.load(path)
            self.assertEqual(editor.pose()["version"], 2)
            self.assertEqual(len(editor.pose()["joints"]), 6)
            self.assertEqual(len(editor.pose()["all_joints"]), 12)
            for slave, master, ratio, offset in editor.mimics:
                self.assertAlmostEqual(editor.data.qpos[editor.model.jnt_qposadr[slave]],
                                       ratio * editor.data.qpos[editor.model.jnt_qposadr[master]] + offset)

    def test_contacts_and_json_roundtrip(self):
        for side in ("right", "left"):
            editor = GraspEditor(side)
            editor.set_joint(2, 0.4)
            editor.position[:] += [0.01, 0.02, -0.01]
            editor.quaternion[:] = rpy_quat([0.2, -0.4, 0.7])
            editor.refresh()
            # Place the block inside the palm to exercise collision reporting.
            geom_id = editor.model.geom(f"{editor.prefix}_hand_geom_1").id
            editor.data.qpos[editor.block_adr:editor.block_adr + 3] = editor.data.geom_xpos[geom_id]
            editor.refresh()
            self.assertTrue(editor.contacts())
            expected = editor.pose()
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / "pose.json"
                editor.save(path)
                editor.reset()
                editor.load(path)
                np.testing.assert_allclose(editor.pose()["hand_world"]["position"], expected["hand_world"]["position"])
                np.testing.assert_allclose(editor.pose()["hand_world"]["quaternion"], expected["hand_world"]["quaternion"])
                np.testing.assert_allclose(editor.data.qpos[editor.qadr], list(expected["joints"].values()))
                np.testing.assert_allclose(editor.pose()["hand_in_block"]["position"], expected["hand_in_block"]["position"])

    def test_rpy_conversion(self):
        for rpy in ([0.2, -0.4, 1.2], [np.pi, 0, -np.pi / 2]):
            quat = rpy_quat(rpy)
            np.testing.assert_allclose(quat_matrix(rpy_quat(quat_rpy(quat))), quat_matrix(quat), atol=1e-12)


if __name__ == "__main__":
    unittest.main()

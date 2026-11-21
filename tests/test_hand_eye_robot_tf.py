"""Verify feedback FK against analytic transforms and MuJoCo's URDF importer."""

import xml.etree.ElementTree as ET

import numpy as np
import pytest

from experiments.hand_eye_robot_tf import DEFAULT_URDF, HandChain


def test_urdf_origin_rotation_joint_axis_and_fixed_tool_offset(tmp_path):
    urdf = tmp_path / "chain.urdf"
    urdf.write_text('''<robot name="test">
      <link name="base"/><link name="wrist"/><link name="hand"/>
      <joint name="torso_joint" type="revolute">
        <parent link="base"/><child link="wrist"/>
        <origin xyz="1 2 3" rpy="0 0 1.5707963267948966"/><axis xyz="1 0 0"/>
      </joint>
      <joint name="tool" type="fixed"><parent link="wrist"/><child link="hand"/>
        <origin xyz="0 1 0"/>
      </joint></robot>''')
    q = np.zeros(35)
    q[12] = np.pi / 2
    expected = np.array([[0, 0, 1, 1], [1, 0, 0, 2], [0, 1, 0, 4], [0, 0, 0, 1]])
    np.testing.assert_allclose(HandChain(urdf, "base", "hand").evaluate(q), expected, atol=1e-12)


def test_actual_h1_2_fk_matches_independent_mujoco_urdf_importer():
    import mujoco

    # Remove mesh geometry only; keep URDF joints, frames and inertias unchanged.
    root = ET.parse(DEFAULT_URDF).getroot()
    for link in root.findall("link"):
        for geometry in list(link.findall("visual")) + list(link.findall("collision")):
            link.remove(geometry)
    root.find("mujoco/compiler").set("fusestatic", "false")
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mujoco.MjData(model)
    chains = {name: HandChain(DEFAULT_URDF, name, "right_base_link")
              for name in ("pelvis", "right_ankle_roll_link")}
    for seed in range(5):
        q = np.random.default_rng(seed).uniform(-.3, .3, 35)
        from experiments.hand_eye_robot_tf import MOTOR_INDEX
        for name, index in MOTOR_INDEX.items():
            data.qpos[model.jnt_qposadr[model.joint(name).id]] = q[index]
        mujoco.mj_forward(model, data)
        hand = model.body("right_base_link").id
        for name, chain in chains.items():
            base = model.body(name).id
            expected = np.eye(4)
            expected[:3, :3] = data.xmat[base].reshape(3, 3).T @ data.xmat[hand].reshape(3, 3)
            expected[:3, 3] = data.xmat[base].reshape(3, 3).T @ (data.xpos[hand] - data.xpos[base])
            np.testing.assert_allclose(chain.evaluate(q), expected, atol=1e-10)


def test_fk_rejects_missing_or_nonfinite_feedback():
    chain = HandChain(DEFAULT_URDF, "pelvis", "right_base_link")
    with pytest.raises(ValueError, match="feedback"):
        chain.evaluate(np.zeros(20))
    q = np.zeros(35)
    q[12] = np.nan
    with pytest.raises(ValueError, match="feedback"):
        chain.evaluate(q)


def test_right_foot_chain_requires_valid_leg_feedback():
    chain = HandChain(DEFAULT_URDF, "right_ankle_roll_link", "right_base_link")
    q = np.zeros(35)
    q[6] = np.nan
    with pytest.raises(ValueError, match="right_hip_yaw_joint"):
        chain.evaluate(q)


def test_fk_rejects_disconnected_links(tmp_path):
    urdf = tmp_path / "disconnected.urdf"
    urdf.write_text('<robot name="test"><link name="base"/><link name="hand"/></robot>')
    with pytest.raises(ValueError, match="common ancestor"):
        HandChain(urdf, "base", "hand")

"""Verify the assembled floating robot against the pinned official FTP URDF."""

import hashlib
import json
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from h1_2_wbc.models import ROBOT_DIR, load_robot, robot_xml_path


def _rpy(value):
    r, p, y = np.fromstring(value, sep=" ")
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def _origin(node):
    transform = np.eye(4)
    if node is not None:
        transform[:3, :3] = _rpy(node.get("rpy", "0 0 0"))
        transform[:3, 3] = np.fromstring(node.get("xyz", "0 0 0"), sep=" ")
    return transform


def _assert_wrist_cameras_mirrored(model, tolerance=5e-4):
    """The two wrist cameras must stay mirror images across the sagittal plane."""
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    mirror = np.diag([1.0, -1.0, 1.0])
    right = model.camera("wrist_camera").id
    left = model.camera("left_wrist_camera").id
    position_error = np.linalg.norm(mirror @ data.cam_xpos[right] - data.cam_xpos[left])
    if position_error > tolerance:
        raise AssertionError(f"Wrist camera positions are not mirrored: {position_error:.3e} m")
    right_rotation = np.asarray(data.cam_xmat[right]).reshape(3, 3)
    left_rotation = np.asarray(data.cam_xmat[left]).reshape(3, 3)
    # The optical axis (-Z) mirrors as a vector; the image-up axis (+Y) too.
    for axis, name in ((2, "view"), (1, "up")):
        error = np.linalg.norm(mirror @ right_rotation[:, axis] - left_rotation[:, axis])
        if error > tolerance:
            raise AssertionError(f"Wrist camera {name} axes are not mirrored: {error:.3e}")


def run():
    source = ROBOT_DIR / "h1_2_with_FTP_hand.urdf"
    manifest = json.loads((ROBOT_DIR / "source.json").read_text())
    assert hashlib.sha256(source.read_bytes()).hexdigest() == manifest["urdf_sha256"]
    for name, expected in manifest["mesh_git_blobs"].items():
        blob = (ROBOT_DIR / "meshes" / name).read_bytes()
        assert hashlib.sha1(f"blob {len(blob)}\0".encode() + blob).hexdigest() == expected, name
    urdf = ET.parse(source).getroot()
    model = load_robot()
    assert (model.nq, model.nv, model.nu, model.neq) == (58, 57, 39, 12)
    assert model.ncam == 2
    for camera_name, body_name in (
        ("wrist_camera", "right_base_link"),
        ("left_wrist_camera", "left_base_link"),
    ):
        camera = model.camera(camera_name)
        assert model.body(camera.bodyid[0]).name == body_name
    for support_name, support_body in (
        ("right_camera_support_visual", "right_camera_support"),
        ("left_camera_support_visual", "left_camera_support"),
    ):
        support = model.geom(support_name).id
        # The wrist supports are render-only accessories.
        assert model.geom_contype[support] == 0
        assert model.geom_conaffinity[support] == 0
        assert model.body(model.geom_bodyid[support]).name == support_body
    _assert_wrist_cameras_mirrored(model)
    root = model.joint("floating_base_joint").id
    assert model.jnt_type[root] == mujoco.mjtJoint.mjJNT_FREE
    links = urdf.findall("link")
    for link in links:
        body = model.body(link.get("name")).id
        inertial = link.find("inertial")
        if inertial is None:
            assert model.body_mass[body] == 0
            continue
        np.testing.assert_allclose(model.body_mass[body], float(inertial.find("mass").get("value")), atol=1e-12)
        origin = _origin(inertial.find("origin"))
        np.testing.assert_allclose(model.body_ipos[body], origin[:3, 3], atol=1e-12)
        i = inertial.find("inertia")
        xx, yy, zz, xy, xz, yz = (float(i.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"))
        expected = origin[:3, :3] @ np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]) @ origin[:3, :3].T
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, model.body_iquat[body])
        rotation = rotation.reshape(3, 3)
        actual = rotation @ np.diag(model.body_inertia[body]) @ rotation.T
        np.testing.assert_allclose(actual, expected, atol=1e-10)
    joints = [j for j in urdf.findall("joint") if j.get("type") != "fixed"]
    active_names = set()
    for j in joints:
        name = j.get("name")
        jid = model.joint(name).id
        limit = j.find("limit")
        np.testing.assert_allclose(model.jnt_axis[jid], np.fromstring(j.find("axis").get("xyz"), sep=" "))
        np.testing.assert_allclose(model.jnt_range[jid], [float(limit.get("lower")), float(limit.get("upper"))])
        np.testing.assert_allclose(
            model.jnt_actfrcrange[jid], [-float(limit.get("effort")), float(limit.get("effort"))]
        )
        assert model.jnt_user[jid, 0] == float(limit.get("velocity"))
        mimic = j.find("mimic")
        if mimic is None:
            active_names.add(name)
            actuator = model.actuator(name).id
            assert model.actuator_trnid[actuator, 0] == jid
            np.testing.assert_allclose(model.actuator_forcerange[actuator], model.jnt_actfrcrange[jid])
        else:
            eq = model.equality(name + "_mimic").id
            assert model.eq_obj1id[eq] == jid
            assert model.eq_obj2id[eq] == model.joint(mimic.get("joint")).id
            np.testing.assert_allclose(
                model.eq_data[eq, :5], [float(mimic.get("offset", "0")), float(mimic.get("multiplier", "1")), 0, 0, 0]
            )
    assert len(active_names) == 39
    # Independently evaluate the URDF tree, including fixed sensor links, at
    # five configurations and a rotated/translated floating pelvis.
    children = {}
    for j in urdf.findall("joint"):
        children.setdefault(j.find("parent").get("link"), []).append(j)
    rng = np.random.default_rng(13)
    maximum_error = 0.0
    for _ in range(5):
        data = mujoco.MjData(model)
        world = np.eye(4)
        world[:3, :3] = _rpy("0.1 -0.2 0.3")
        world[:3, 3] = [0.2, -0.1, 1.1]
        address = model.jnt_qposadr[root]
        data.qpos[address : address + 3] = world[:3, 3]
        mujoco.mju_mat2Quat(data.qpos[address + 3 : address + 7], world[:3, :3].ravel())
        positions = {}
        for j in joints:
            limit = j.find("limit")
            mimic = j.find("mimic")
            if mimic is None:
                value = float(np.clip(rng.uniform(-0.15, 0.15), float(limit.get("lower")), float(limit.get("upper"))))
            else:
                value = (
                    float(mimic.get("offset", "0"))
                    + float(mimic.get("multiplier", "1")) * positions[mimic.get("joint")]
                )
            positions[j.get("name")] = value
            data.qpos[model.jnt_qposadr[model.joint(j.get("name")).id]] = value
        expected = {"pelvis": world}

        def visit(parent):
            for j in children.get(parent, []):
                transform = _origin(j.find("origin"))
                if j.get("type") != "fixed":
                    axis = np.fromstring(j.find("axis").get("xyz"), sep=" ")
                    angle = positions[j.get("name")]
                    cross = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
                    rotation = np.eye(4)
                    rotation[:3, :3] = np.eye(3) + np.sin(angle) * cross + (1 - np.cos(angle)) * (cross @ cross)
                    transform = transform @ rotation
                child = j.find("child").get("link")
                expected[child] = expected[parent] @ transform
                visit(child)

        visit("pelvis")
        mujoco.mj_forward(model, data)
        for name, transform in expected.items():
            bid = model.body(name).id
            np.testing.assert_allclose(data.xpos[bid], transform[:3, 3], atol=1e-9)
            np.testing.assert_allclose(data.xmat[bid].reshape(3, 3), transform[:3, :3], atol=1e-9)
            maximum_error = max(maximum_error, float(np.linalg.norm(data.xpos[bid] - transform[:3, 3])))
    cached = mujoco.MjModel.from_xml_path(str(robot_xml_path()))
    for field in (
        "body_pos",
        "body_quat",
        "body_mass",
        "body_ipos",
        "body_inertia",
        "body_iquat",
        "jnt_axis",
        "jnt_range",
        "jnt_actfrcrange",
        "jnt_user",
        "dof_damping",
        "dof_armature",
        "dof_frictionloss",
        "eq_data",
        "actuator_ctrlrange",
        "actuator_forcerange",
    ):
        np.testing.assert_allclose(getattr(cached, field), getattr(model, field), atol=1e-12, rtol=1e-12, err_msg=field)
    result = dict(
        official_commit=manifest["commit"],
        links=len(links),
        physical_joints=len(joints),
        active_joints=len(active_names),
        mimic_constraints=model.neq,
        floating_base=True,
        total_mass_kg=float(model.body_mass.sum()),
        verified_meshes=len(manifest["mesh_git_blobs"]),
        maximum_fk_error_m=maximum_error,
    )
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    run()

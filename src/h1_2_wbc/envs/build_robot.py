"""Convert the pinned official Inspire FTP URDF into separate MJCF submodels."""

import xml.etree.ElementTree as ET
from pathlib import Path

import hydra
import numpy as np

from h1_2_wbc.configuration import CONFIG_DIR
from h1_2_wbc.paths import ASSET_DIR, OUTPUT_DIR
from h1_2_wbc.transforms import quat_matrix, rpy_quat


def _numbers(values):
    return " ".join(format(float(x), ".17g") for x in values)


def _vector(node, key, default="0 0 0"):
    return np.fromstring(node.get(key, default) if node is not None else default, sep=" ")


def build(output_dir=None, urdf_path=None):
    """Write body.xml, left_hand.xml, right_hand.xml and shared defaults.

    Link frames, masses, inertia tensors, limits, axes and mimic coefficients
    come from the URDF. Only the torso collision and simulator defaults differ.
    Meshes are referenced by filename and must be provided in output_dir/meshes.
    """
    out = Path(output_dir) if output_dir is not None else OUTPUT_DIR / "robot_sources"
    out.mkdir(parents=True, exist_ok=True)
    source = Path(urdf_path) if urdf_path is not None else ASSET_DIR / "h1_2/h1_2_with_FTP_hand.urdf"
    urdf = ET.parse(source).getroot()
    links = {link.get("name"): link for link in urdf.findall("link")}
    children = {}
    for joint in urdf.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint)
    materials = {m.get("name"): m for m in urdf.findall("material")}
    hand_roots = {"left_base_link", "right_base_link"}

    defaults = ET.fromstring("""<mujoco><default>
      <default class="robot_joint"><joint damping="1" armature="0.1" frictionloss="0.2"/></default>
      <default class="hand_joint"><joint damping="0.1" armature="0.01" frictionloss="0"/></default>
      <default class="robot_visual"><geom contype="0" conaffinity="0" group="1" density="0"/></default>
      <default class="robot_collision"><geom contype="1" conaffinity="2" group="3" density="0"
        condim="4" friction="2.5 0.01 0.001" solref="0.004 1" solimp="0.95 0.99 0.001"/></default>
      <default class="hand_transmission"><equality solref="0.004 1" solimp="0.999 0.9999 0.0001"/></default>
    </default></mujoco>""")
    ET.indent(defaults)
    ET.ElementTree(defaults).write(out / "defaults.xml", encoding="utf-8", xml_declaration=True)

    for root_name, filename, hand in (
        ("pelvis", "body.xml", False),
        ("left_base_link", "left_hand.xml", True),
        ("right_base_link", "right_hand.xml", True),
    ):
        root = ET.Element("mujoco", model=filename.removesuffix(".xml"))
        ET.SubElement(root, "include", file="defaults.xml")
        ET.SubElement(
            root,
            "compiler",
            angle="radian",
            meshdir="meshes",
            autolimits="true",
            fusestatic="false",
            inertiafromgeom="false",
        )
        ET.SubElement(
            root,
            "option",
            timestep="0.002",
            integrator="implicitfast",
            cone="elliptic",
            impratio="10",
            iterations="100",
        )
        ET.SubElement(root, "size", nuser_jnt="1")
        asset = ET.SubElement(root, "asset")
        world = ET.SubElement(root, "worldbody")
        actuator = ET.SubElement(root, "actuator")
        equality = ET.SubElement(root, "equality")
        sensor = ET.SubElement(root, "sensor")
        mesh_names = set()

        def add_link(name, parent, joint=None):
            link = links[name]
            attrs = {"name": name}
            if joint is not None:
                origin = joint.find("origin")
                attrs.update(pos=_numbers(_vector(origin, "xyz")), quat=_numbers(rpy_quat(_vector(origin, "rpy"))))
            elif name == "pelvis":
                attrs["pos"] = "0 0 1.03"
            body = ET.SubElement(parent, "body", attrs)
            inertial = link.find("inertial")
            if inertial is not None:
                origin = inertial.find("origin")
                inertia = inertial.find("inertia")
                xx, yy, zz, xy, xz, yz = (float(inertia.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"))
                tensor = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
                rot = quat_matrix(rpy_quat(_vector(origin, "rpy")))
                tensor = rot @ tensor @ rot.T
                ET.SubElement(
                    body,
                    "inertial",
                    pos=_numbers(_vector(origin, "xyz")),
                    mass=inertial.find("mass").get("value"),
                    fullinertia=_numbers(
                        [tensor[0, 0], tensor[1, 1], tensor[2, 2], tensor[0, 1], tensor[0, 2], tensor[1, 2]]
                    ),
                )
            if name == "pelvis":
                ET.SubElement(body, "freejoint", name="floating_base_joint")
            if joint is not None and joint.get("type") != "fixed":
                limit = joint.find("limit")
                joint_name = joint.get("name")
                effort = float(limit.get("effort"))
                ET.SubElement(
                    body,
                    "joint",
                    name=joint_name,
                    type="hinge",
                    axis=joint.find("axis").get("xyz"),
                    range=f"{limit.get('lower')} {limit.get('upper')}",
                    actuatorfrcrange=f"{-effort} {effort}",
                    user=limit.get("velocity", "0"),
                    **{"class": "hand_joint" if hand else "robot_joint"},
                )
                mimic = joint.find("mimic")
                if mimic is None:
                    ET.SubElement(
                        actuator,
                        "motor",
                        name=joint_name,
                        joint=joint_name,
                        ctrllimited="true",
                        forcelimited="true",
                        ctrlrange=f"{-effort} {effort}",
                        forcerange=f"{-effort} {effort}",
                    )
                else:
                    ET.SubElement(
                        equality,
                        "joint",
                        name=joint_name + "_mimic",
                        joint1=joint_name,
                        joint2=mimic.get("joint"),
                        polycoef=f"{mimic.get('offset', '0')} {mimic.get('multiplier', '1')} 0 0 0",
                        **{"class": "hand_transmission"},
                    )
            for tag in ("visual", "collision"):
                for index, element in enumerate(link.findall(tag)):
                    if tag == "collision" and name == "torso_link":
                        ET.SubElement(
                            body,
                            "geom",
                            name="torso_collision",
                            type="box",
                            pos="0 0 0.25",
                            size="0.12 0.16 0.28",
                            **{"class": "robot_collision"},
                        )
                        continue
                    geometry = element.find("geometry")
                    if geometry is None:
                        continue
                    origin = element.find("origin")
                    geom = {
                        "name": f"{name}_{tag}_{index}",
                        "pos": _numbers(_vector(origin, "xyz")),
                        "quat": _numbers(rpy_quat(_vector(origin, "rpy"))),
                        "class": "robot_visual" if tag == "visual" else "robot_collision",
                    }
                    mesh = geometry.find("mesh")
                    if mesh is not None:
                        mesh_file = Path(mesh.get("filename")).name
                        mesh_name = Path(mesh_file).stem
                        if mesh_name not in mesh_names:
                            item = {"name": mesh_name, "file": mesh_file}
                            if mesh.get("scale"):
                                item["scale"] = mesh.get("scale")
                            ET.SubElement(asset, "mesh", item)
                            mesh_names.add(mesh_name)
                        geom.update(type="mesh", mesh=mesh_name)
                    elif geometry.find("box") is not None:
                        geom.update(type="box", size=_numbers(_vector(geometry.find("box"), "size") / 2))
                    elif geometry.find("cylinder") is not None:
                        g = geometry.find("cylinder")
                        geom.update(type="cylinder", size=f"{g.get('radius')} {float(g.get('length')) / 2}")
                    elif geometry.find("sphere") is not None:
                        geom.update(type="sphere", size=geometry.find("sphere").get("radius"))
                    else:
                        raise ValueError(f"Unsupported URDF geometry for {name}")
                    material = element.find("material")
                    if material is not None:
                        material = (
                            material if material.find("color") is not None else materials.get(material.get("name"))
                        )
                    geom["rgba"] = (
                        material.find("color").get("rgba")
                        if material is not None and material.find("color") is not None
                        else ("0.9 0.9 0.9 1" if hand else "0.1 0.1 0.1 1")
                    )
                    ET.SubElement(body, "geom", geom)
            if name == "imu_link":
                ET.SubElement(body, "site", name="imu", size="0.005", group="5")
                ET.SubElement(sensor, "gyro", name="imu-angular-velocity", site="imu")
                ET.SubElement(sensor, "accelerometer", name="imu-linear-acceleration", site="imu")
            for child in children.get(name, []):
                child_name = child.find("child").get("link")
                if child_name in hand_roots and not hand:
                    origin = child.find("origin")
                    ET.SubElement(
                        body,
                        "frame",
                        name=child_name.replace("base_link", "hand_mount"),
                        pos=_numbers(_vector(origin, "xyz")),
                        quat=_numbers(rpy_quat(_vector(origin, "rpy"))),
                    )
                else:
                    add_link(child_name, body, child)
            return body

        add_link(root_name, world)
        for element in (actuator, equality, sensor, asset):
            if len(element) == 0:
                root.remove(element)
        ET.indent(root)
        ET.ElementTree(root).write(out / filename, encoding="utf-8", xml_declaration=True)
    return out


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="model")
def main(config):
    print(build(Path(config.output_dir) if config.output_dir else None, Path(config.urdf) if config.urdf else None))


if __name__ == "__main__":
    main()

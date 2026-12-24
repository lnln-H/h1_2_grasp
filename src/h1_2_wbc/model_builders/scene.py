"""Compose one robot XML with a separate task XML, without procedural geometry."""

import copy
import xml.etree.ElementTree as ET
from pathlib import Path

import hydra
import mujoco
import numpy as np
from omegaconf import OmegaConf

from h1_2_wbc.configuration import CONFIG_DIR, asset_path, timing
from h1_2_wbc.joints import is_hand_joint
from h1_2_wbc.models import robot_xml_tree
from h1_2_wbc.paths import PROJECT_DIR
from h1_2_wbc.objects import load_object
from h1_2_wbc.transforms import quat_matrix


def _read_scene(path):
    root = ET.parse(path).getroot()
    for include in list(root.findall("include")):
        included = _read_scene(path.parent / include.get("file"))
        root.remove(include)
        for section in included:
            target = root.find(section.tag)
            if target is None:
                root.append(copy.deepcopy(section))
            else:
                target.extend(copy.deepcopy(list(section)))
    return root


def build_scene(config, output_dir):
    """Return a validated, self-contained generated scene path and controller metadata."""
    dt, _, _ = timing(config)
    sim, robot = config.simulation, config.simulation.robot
    root = robot_xml_tree(*(asset_path(robot[key]) for key in ("body_xml", "left_hand_xml", "right_hand_xml")))
    root.set("model", "h1_2_" + Path(config.scene.xml).stem)
    root.find("compiler").set("inertiafromgeom", "auto")
    root.find("option").attrib.update(
        timestep=str(dt),
        gravity=" ".join(map(str, sim.gravity)),
        integrator=sim.integrator,
        cone=sim.cone,
        impratio=str(sim.impratio),
        iterations=str(sim.iterations),
    )
    world = root.find("worldbody")
    pelvis = world.find("body[@name='pelvis']")
    if not isinstance(robot.floating_base, bool):
        raise ValueError("simulation.robot.floating_base must be a boolean")
    if not robot.floating_base:
        pelvis.remove(pelvis.find("freejoint[@name='floating_base_joint']"))
    position = list(config.scene.robot_position)
    if config.controller.standing.enabled:
        if not robot.floating_base:
            raise ValueError("Standing policy requires simulation.robot.floating_base=true")
        position[2] = float(config.controller.standing.pelvis_height)
    pelvis.set("pos", " ".join(map(str, position)))
    pelvis.set("quat", " ".join(map(str, config.scene.robot_quaternion)))
    for geom in world.iter("geom"):
        if geom.get("class") == "robot_collision":
            geom.set("conaffinity", "3" if robot.self_collision else "2")
    sensors = ET.parse(asset_path(config.scene.sensors_xml)).getroot()
    if config.task.get("grasp_side", "right") == "left":
        sensors.find(".//body[@name='right_palm_force_sensor']").set("name", "left_palm_force_sensor")
    for src in sensors.iter("body"):
        dst = world.find(f".//body[@name='{src.get('name')}']")
        if dst is None:
            raise ValueError(f"Unknown sensor attachment body: {src.get('name')}")
        # The wrist camera is mounted in the robot body chain now, so only tool
        # sites are merged in from the scene sensor file.
        dst.extend(copy.deepcopy([e for e in src if e.tag == "site"]))
    scene = _read_scene(asset_path(config.scene.xml))
    for section in scene:
        target = root.find(section.tag)
        if section.tag in ("visual", "statistic") and target is not None:
            root.remove(target)
            target = None
        if target is None:
            root.append(copy.deepcopy(section))
        else:
            target.extend(copy.deepcopy(list(section)))
    bounds = config.scene.get("tabletop_xy_bounds")
    if bounds is not None:
        bounds = np.asarray(bounds, dtype=float)
        table = root.find(".//body[@name='table']")
        tabletop = root.find(".//geom[@name='tabletop']")
        if (bounds.shape != (2, 2) or not np.isfinite(bounds).all()
                or np.any(bounds[:, 0] >= bounds[:, 1])):
            raise ValueError("scene.tabletop_xy_bounds must contain finite ascending X/Y bounds")
        if (table is None or tabletop is None or tabletop.get("type", "box") != "box"
                or any(key in node.attrib for node in (table, tabletop)
                       for key in ("quat", "euler", "axisangle", "xyaxes", "zaxis"))):
            raise ValueError("Tabletop bounds require an axis-aligned table and box tabletop")
        table_position = np.fromstring(table.get("pos", "0 0 0"), sep=" ")
        geom_position = np.fromstring(tabletop.get("pos", "0 0 0"), sep=" ")
        geom_size = np.fromstring(tabletop.get("size"), sep=" ")
        geom_position[:2] = bounds.mean(axis=1) - table_position[:2]
        geom_size[:2] = (bounds[:, 1] - bounds[:, 0]) / 2
        tabletop.set("pos", " ".join(map(str, geom_position)))
        tabletop.set("size", " ".join(map(str, geom_size)))
    if config.scene.get("object_size") is not None:
        raise ValueError("Select object_asset or edit assets/objects/<id>.yaml; scene.object_size is no longer independent")
    object_geom = root.find(".//geom[@name='object_geom']")
    object_spec = None
    if object_geom is not None:
        object_spec = load_object(config.object_asset)
        # Perception overrides must not silently disagree with the physical geometry.
        object_spec.require_size(2 * np.asarray(config.perception.object.half_extents, dtype=float),
                                 "perception.object.half_extents")
        if (Path(config.perception.pose_tracker.mesh_path).resolve() != object_spec.mesh_path
                or float(config.perception.pose_tracker.mesh_scale) != 1.0):
            raise ValueError("Perception mesh and scale must come from the selected object_asset")
        object_geom.attrib.update(object_spec.geom_attributes())
        body = root.find(".//body[@name='object']")
        tabletop = root.find(".//geom[@name='tabletop']")
        if body is not None and tabletop is not None:
            table = root.find(".//body[@name='table']")
            table_z = float(table.get("pos", "0 0 0").split()[2])
            table_z += float(tabletop.get("pos", "0 0 0").split()[2])
            table_z += float(tabletop.get("size").split()[2])
            quat = np.fromstring(body.get("quat", "1 0 0 0"), sep=" ")
            quat /= np.linalg.norm(quat)
            half_height = np.abs(quat_matrix(quat)[2]) @ np.asarray(object_spec.half_extents_m)
            position = np.fromstring(body.get("pos", "0 0 0"), sep=" ")
            position[2] = table_z + half_height
            body.set("pos", " ".join(map(str, position)))
    # Gravity acts on every dynamic body, including the robot.
    for body in world.iter("body"):
        body.set("gravcomp", "0")
    # Apply exactly the editor's contact profile to all colliders, including the
    # robot's named defaults. Keep masks and visual-only geoms from their XML.
    for geom in root.iter("geom"):
        if geom.get("class") == "robot_visual" or geom.get("contype") == "0":
            continue
        for key, value in OmegaConf.to_container(sim.contact).items():
            geom.set(key, " ".join(map(str, value)) if isinstance(value, list) else str(value))
    if object_spec is not None:
        # Object material is authoritative; the general contact profile applies to other geoms.
        object_geom.set("friction", " ".join(map(str, object_spec.friction)))
    # Keep official hand assets unchanged, but preserve the task controller's
    # previously validated right-hand effort range in the generated scene.
    hand_limit = float(config.controller.hand.effort_limit)
    right_fingers = ("right_thumb_", "right_index_", "right_middle_", "right_ring_", "right_little_")
    for joint in root.iter("joint"):
        if joint.get("name", "").startswith(right_fingers) and joint.get("actuatorfrcrange") is not None:
            joint.set("actuatorfrcrange", f"{-hand_limit} {hand_limit}")
    for motor in root.findall("actuator/motor"):
        if motor.get("joint", "").startswith(right_fingers):
            motor.set("ctrlrange", f"{-hand_limit} {hand_limit}")
            motor.set("forcerange", f"{-hand_limit} {hand_limit}")
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    path = out / "scene.xml"
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
    model = mujoco.MjModel.from_xml_path(str(path))
    actuators = []
    for aid in range(model.nu):
        joint = model.joint(model.actuator_trnid[aid, 0]).name
        category = (
            "hand"
            if is_hand_joint(joint)
            else "wrist"
            if "wrist" in joint
            else "arm"
            if "shoulder" in joint or "elbow" in joint
            else "body"
        )
        gains = config.controller[category]
        actuators.append(
            dict(joint=joint, kp=gains.kp, kd=gains.kd, limit=float(max(abs(model.actuator_ctrlrange[aid]))))
        )
    table_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "tabletop")
    table = model.geom(table_id) if table_id >= 0 else None
    table_height = (
        float(model.geom_pos[table.id, 2] + model.body_pos[model.geom_bodyid[table.id], 2] + table.size[2])
        if table
        else None
    )
    metadata = dict(
        scene_path=str(path.resolve()),
        robot_model="H1-2 + Inspire FTP Hand",
        base_fixed=not robot.floating_base,
        actuators=actuators,
        table_height=table_height,
    )
    return path, metadata


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="config")
def cli(config):
    path, _ = build_scene(config, PROJECT_DIR / config.run.output_dir / "scene")
    print(path)


if __name__ == "__main__":
    cli()

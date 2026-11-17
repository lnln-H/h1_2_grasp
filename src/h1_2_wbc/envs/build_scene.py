"""Compose one robot XML with a separate task XML, without procedural geometry."""

import copy
import xml.etree.ElementTree as ET
from pathlib import Path

import hydra
import mujoco
from omegaconf import OmegaConf

from h1_2_wbc.configuration import CONFIG_DIR, asset_path, timing
from h1_2_wbc.joints import is_hand_joint
from h1_2_wbc.models import robot_xml_tree
from h1_2_wbc.paths import PROJECT_DIR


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
    object_size = config.scene.get("object_size")
    if object_size is not None:
        # Optional pose-estimation experiment. Modify only the generated scene;
        # the source XML and normal robot/grasp geometry remain untouched.
        import numpy as np
        size = np.asarray(object_size, dtype=float)
        if size.shape != (3,) or not np.isfinite(size).all() or np.any(size <= 0):
            raise ValueError("scene.object_size must contain three positive finite metres")
        if not bool(config.task.get("pose_only", False)):
            raise ValueError("scene.object_size is limited to pose-only experiments; grasp poses need recalibration")
        geom = root.find(".//default[@class='grasp_object']/geom")
        body = world.find("body[@name='object']")
        if geom is None or body is None:
            raise ValueError("pose-only object-size override requires the grasp object")
        old_half_height = float(geom.get("size").split()[2])
        geom.set("size", " ".join(str(v / 2.0) for v in size))
        pos = [float(v) for v in body.get("pos").split()]
        pos[2] += size[2] / 2.0 - old_half_height
        body.set("pos", " ".join(map(str, pos)))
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

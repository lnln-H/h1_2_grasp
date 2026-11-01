"""Assemble the downloaded repository's complete H1-2 into the vision workbench.

Keep the repository's link transforms, inertias, meshes and hand transmissions.
Only fix the pelvis, add task sensors/environment, and replace position drives
with torque motors for the workbench's low stiffness PD controller.
"""

import copy
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco

from h1_2_wbc.paths import ASSET_DIR, WORKBENCH_DIR


def build(output_dir=None):
    out = Path(output_dir) if output_dir is not None else WORKBENCH_DIR
    out.mkdir(parents=True, exist_ok=True)
    baseline = ASSET_DIR / "workbench/wall_switch_environment.xml"
    config_baseline = ASSET_DIR / "workbench/wall_switch_defaults.json"
    original = ET.parse(baseline).getroot()
    model = mujoco.MjModel.from_xml_path(str(ASSET_DIR / "h1_2/h1_2.xml"))
    flat = out / ".switch_robot_flat.xml"
    mujoco.mj_saveLastXML(str(flat), model)
    root = ET.parse(flat).getroot()
    # MuJoCo attach serialization emits duplicate anonymous defaults; the
    # parent already contains the identical shared defaults.
    defaults = root.find("default")
    for child in list(defaults):
        if child.tag == "default" and not child.get("class"):
            defaults.remove(child)
    root.set("model", "TJ-ROLI H1-2 | wrist vision wall switch")
    root.find("compiler").set("meshdir", str(ASSET_DIR / "h1_2/meshes"))
    opt = root.find("option")
    opt.attrib.update(timestep=".002", integrator="implicitfast", cone="elliptic", iterations="80")
    for tag in ("visual", "statistic"):
        old = root.find(tag)
        if old is not None:
            root.remove(old)
        root.append(copy.deepcopy(original.find(tag)))
    world = root.find("worldbody")
    pelvis = world.find("body[@name='pelvis']")
    pelvis.remove(pelvis.find("joint"))
    for body in world.iter("body"):
        body.set("gravcomp", "1")
    for joint in world.iter("joint"):
        hand_joint = joint.get("name", "").startswith(("L_", "R_"))
        joint.set("armature", ".0002" if hand_joint else ".02")
        joint.set("damping", ".015" if hand_joint else ".5")
    for geom in world.iter("geom"):
        # Resolve inherited visual/collision flags through the compiled model.
        # Flat XML retains explicit classes, so inspect class plus local flags.
        visual = geom.get("class") in ("h1_visual", "inspire_visual") or geom.get("contype") == "0"
        geom.set("contype", "0" if visual else "1")
        geom.set("conaffinity", "0" if visual else "2")
        if not visual:
            geom.attrib.update(friction="1 .008 .0002", condim="4", solref=".012 1")
    # Reuse task camera and tool sites, leaving repository hand geometry intact.
    for bn in ("R_hand_base_link", "R_index_intermediate"):
        dst = world.find(f".//body[@name='{bn}']")
        src = original.find(f"worldbody/.//body[@name='{bn}']")
        for element in src:
            if element.tag in ("camera", "site"):
                dst.append(copy.deepcopy(element))
    for element in original.find("worldbody"):
        if element.tag != "body" or element.get("name") != "pelvis":
            world.append(copy.deepcopy(element))
    for element in original.find("asset"):
        if element.tag in ("texture", "material"):
            root.find("asset").append(copy.deepcopy(element))
    contact = root.find("contact")
    if contact is None:
        contact = ET.SubElement(root, "contact")
    ET.SubElement(contact, "exclude", body1="switch_panel", body2="rocker")
    old_act = root.find("actuator")
    names = [a.get("joint") for a in old_act]
    root.remove(old_act)
    act = ET.SubElement(root, "actuator")
    config = json.loads(config_baseline.read_text())
    config.update(
        robot_source="TJ-ROLI/newton_h1_2_scene",
        source_commit="deeb7a226ffb6a122b4d6ba69a59f958d7f7708f",
        asset_root=str(ASSET_DIR),
        actuators=[],
    )
    for name in names:
        j = model.joint(name).id
        hand = name.startswith(("L_", "R_"))
        limit = min(0.45 if hand else 45.0, float(max(abs(model.jnt_actfrcrange[j])) or 45.0))
        if hand:
            kp, kd = 1.4, 0.045
        elif "wrist" in name:
            kp, kd = 14.0, 1.0
        elif "shoulder" in name or "elbow" in name:
            kp, kd = 35.0, 2.5
        else:
            kp, kd = 55.0, 4.0
        ET.SubElement(
            act, "motor", name=name + "_motor", joint=name, gear="1", ctrllimited="true", ctrlrange=f"{-limit} {limit}"
        )
        config["actuators"].append(dict(joint=name, kp=kp, kd=kd, limit=limit))
    ET.indent(root)
    ET.ElementTree(root).write(out / "scene.xml", encoding="utf-8", xml_declaration=True)
    (out / "robot_config.json").write_text(json.dumps(config, indent=2))
    m = mujoco.MjModel.from_xml_path(str(out / "scene.xml"))
    print(f"Repository model: {m.nu} motors, {m.neq} transmissions, fixed pelvis")


if __name__ == "__main__":
    build()

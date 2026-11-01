"""Assemble the downloaded repository's complete H1-2 into the vision workbench.

Keep the repository's link transforms, inertias, meshes and hand transmissions.
Keep the floating pelvis and official motors; add task sensors/environment and
configure a joint PD controller for manipulation debugging.
"""

import copy
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco

from h1_2_wbc.models import ROBOT_DIR, load_robot, robot_fingerprint, robot_xml_path
from h1_2_wbc.paths import ASSET_DIR, WORKBENCH_DIR


def scene_fingerprint():
    digest = hashlib.sha256(robot_fingerprint().encode())
    digest.update(Path(__file__).read_bytes())
    for name in ("wall_switch_environment.xml", "wall_switch_defaults.json"):
        digest.update((ASSET_DIR / "workbench" / name).read_bytes())
    return digest.hexdigest()


def build(output_dir=None):
    out = Path(output_dir) if output_dir is not None else WORKBENCH_DIR
    out.mkdir(parents=True, exist_ok=True)
    baseline = ASSET_DIR / "workbench/wall_switch_environment.xml"
    config_baseline = ASSET_DIR / "workbench/wall_switch_defaults.json"
    original = ET.parse(baseline).getroot()
    model = load_robot()
    root = ET.parse(robot_xml_path()).getroot()
    # MuJoCo attach serialization emits duplicate anonymous defaults; the
    # parent already contains the identical shared defaults.
    defaults = root.find("default")
    for child in list(defaults):
        if child.tag == "default" and not child.get("class"):
            defaults.remove(child)
    root.set("model", "TJ-ROLI H1-2 | wrist vision wall switch")
    root.find("compiler").set("meshdir", str(ASSET_DIR / "h1_2/meshes"))
    # Robot links retain explicit official inertias; environment blocks without
    # an inertial element derive theirs from the template's geom mass.
    root.find("compiler").set("inertiafromgeom", "auto")
    opt = root.find("option")
    opt.attrib.update(timestep=".002", integrator="implicitfast", cone="elliptic", iterations="80")
    for tag in ("visual", "statistic"):
        old = root.find(tag)
        if old is not None:
            root.remove(old)
        root.append(copy.deepcopy(original.find(tag)))
    world = root.find("worldbody")
    for body in world.iter("body"):
        body.set("gravcomp", "1")
    for geom in world.iter("geom"):
        # Resolve inherited visual/collision flags through the compiled model.
        # Flat XML retains explicit classes, so inspect class plus local flags.
        visual = geom.get("class") in ("robot_visual",) or geom.get("contype") == "0"
        geom.set("contype", "0" if visual else "1")
        geom.set("conaffinity", "0" if visual else "2")
        if not visual:
            geom.attrib.update(friction="1 .008 .0002", condim="4", solref=".012 1")
    # Reuse task camera and tool sites, leaving repository hand geometry intact.
    for bn in ("right_base_link", "right_index_2", "right_palm_force_sensor"):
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
    origin = json.loads((ROBOT_DIR / "source.json").read_text())
    config.update(
        robot_source=origin["repository"],
        source_commit=origin["commit"],
        hand_model="Inspire FTP Hand",
        asset_root=str(ASSET_DIR),
        robot_fingerprint=robot_fingerprint(),
        scene_fingerprint=scene_fingerprint(),
        base_fixed=False,
        actuators=[],
    )
    for name in names:
        j = model.joint(name).id
        hand = any(digit in name for digit in ("thumb_", "index_", "middle_", "ring_", "little_"))
        limit = float(max(abs(model.jnt_actfrcrange[j])))
        if hand:
            kp, kd = 10.0, 0.05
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
    m = mujoco.MjModel.from_xml_path(str(out / "scene.xml"))
    (out / "robot_config.json").write_text(json.dumps(config, indent=2))
    print(
        f"Repository model: {m.nu} motors, {m.neq} transmissions, floating pelvis, gravity compensation for manipulation debugging"
    )


if __name__ == "__main__":
    build()

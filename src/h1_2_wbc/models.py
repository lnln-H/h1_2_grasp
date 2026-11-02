"""One floating H1-2 body with independently reusable Inspire FTP hands."""

import copy
import hashlib
import xml.etree.ElementTree as ET
from pathlib import Path

import hydra
import mujoco

from h1_2_wbc.configuration import CONFIG_DIR
from h1_2_wbc.paths import ASSET_DIR, OUTPUT_DIR, PROJECT_DIR

ROBOT_DIR = ASSET_DIR / "h1_2"
MODEL_ID = "unitree_h1_2_inspire_ftp"


def robot_fingerprint():
    digest = hashlib.sha256(str(ROBOT_DIR).encode())
    digest.update(Path(__file__).read_bytes())
    for name in ("body.xml", "left_hand.xml", "right_hand.xml", "defaults.xml", "source.json"):
        digest.update((ROBOT_DIR / name).read_bytes())
    for name in ("left_d345i_support.stl", "right_d345i_support.stl"):
        digest.update((ROBOT_DIR / "meshes" / name).read_bytes())
    return digest.hexdigest()


def robot_spec():
    """Attach the original hand roots at the official URDF wrist transforms."""
    spec = mujoco.MjSpec.from_file(str(ROBOT_DIR / "body.xml"))
    for side in ("left", "right"):
        hand = mujoco.MjSpec.from_file(str(ROBOT_DIR / f"{side}_hand.xml"))
        spec.frame(f"{side}_hand_mount").attach_body(hand.body(f"{side}_base_link"), prefix="", suffix="")
    spec.modelname = MODEL_ID
    return spec


def load_robot():
    return robot_spec().compile()


def robot_xml_tree(body_xml=None, left_hand_xml=None, right_hand_xml=None):
    """Assemble XML source elements without rounding official numeric values."""
    body_xml = Path(body_xml) if body_xml is not None else ROBOT_DIR / "body.xml"
    hand_xmls = {
        "left": Path(left_hand_xml) if left_hand_xml is not None else ROBOT_DIR / "left_hand.xml",
        "right": Path(right_hand_xml) if right_hand_xml is not None else ROBOT_DIR / "right_hand.xml",
    }
    root = ET.parse(body_xml).getroot()
    root.set("model", MODEL_ID)
    include = root.find("include")
    root.remove(include)
    root.insert(0, ET.parse(body_xml.parent / include.get("file")).getroot().find("default"))
    for side in ("left", "right"):
        hand = ET.parse(hand_xmls[side]).getroot()
        palm = copy.deepcopy(hand.find(f"worldbody/body[@name='{side}_base_link']"))
        for parent in root.iter():
            frame = parent.find(f"frame[@name='{side}_hand_mount']")
            if frame is not None:
                palm.set("pos", frame.get("pos"))
                palm.set("quat", frame.get("quat"))
                index = list(parent).index(frame)
                parent.remove(frame)
                parent.insert(index, palm)
                break
        for tag in ("asset", "actuator", "equality", "sensor"):
            elements = hand.find(tag)
            if elements is not None:
                destination = root.find(tag)
                if destination is None:
                    destination = ET.SubElement(root, tag)
                destination.extend(copy.deepcopy(list(elements)))
    root.find("compiler").set("meshdir", str(body_xml.parent / "meshes"))
    for mesh in root.findall("asset/mesh"):
        mesh.set("file", Path(mesh.get("file")).name)
    return root


def robot_xml_path(output_dir=None):
    """Generate the same assembled model for tools requiring a file (Newton)."""
    directory = Path(output_dir) if output_dir is not None else OUTPUT_DIR / "models"
    path = directory / "h1_2.xml"
    stamp = directory / "h1_2.sha256"
    fingerprint = robot_fingerprint()
    if not path.exists() or not stamp.exists() or stamp.read_text() != fingerprint:
        # MjSpec.to_xml rounds some numeric attributes. Assemble from the same
        # source elements instead, retaining every official decimal digit.
        root = robot_xml_tree()
        directory.mkdir(parents=True, exist_ok=True)
        ET.indent(root)
        ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
        mujoco.MjModel.from_xml_path(str(path))
        stamp.write_text(fingerprint)
    return path


def load_table_scene():
    scene = mujoco.MjSpec.from_file(str(ROBOT_DIR / "scene.xml"))
    scene.attach(robot_spec(), frame=scene.frame("robot_mount"), prefix="", suffix="")
    return scene.compile()


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="export")
def main(config):
    """Export the assembled floating model for native MuJoCo viewers."""
    print(robot_xml_path(PROJECT_DIR / config.output_dir))


if __name__ == "__main__":
    main()

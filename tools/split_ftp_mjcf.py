"""Split the legacy monolithic H1_2 + FTP-hand MJCF into reusable models.

This is a repository maintenance tool, not a runtime dependency.  It keeps the
original element text intact and only moves hand-owned elements into the child
model used by MuJoCo's ``attach`` meta-element.
"""

from __future__ import annotations

import re

from h1_2_scene.paths import ASSET_DIR

MODEL_DIR = ASSET_DIR / "h1_2_ftp"
SOURCE = MODEL_DIR / "scene_h1_2_with_FTP_hand.xml"


def body_block(lines: list[str], body_name: str) -> tuple[int, int, list[str]]:
    start = next(i for i, line in enumerate(lines) if f'<body name="{body_name}"' in line)
    depth = 0
    for i in range(start, len(lines)):
        depth += len(re.findall(r"<body(?:\s|>)", lines[i]))
        depth -= lines[i].count("</body>")
        if depth == 0:
            return start, i + 1, lines[start : i + 1]
    raise ValueError(f"unclosed body: {body_name}")


def section(lines: list[str], tag: str) -> tuple[int, int, list[str]]:
    start = next(i for i, line in enumerate(lines) if line.strip() == f"<{tag}>")
    end = next(i for i in range(start + 1, len(lines)) if lines[i].strip() == f"</{tag}>")
    return start, end + 1, lines[start : end + 1]


def is_hand_reference(line: str) -> bool:
    return bool(
        re.search(
            r'(?:name|joint|joint1|joint2|body1|body2)="(?:mimic_)?(?:left|right)_(?:base_link|palm|thumb|index|middle|ring|little)',
            line,
        )
    )


def main() -> None:
    lines = SOURCE.read_text(encoding="utf-8").splitlines(keepends=True)
    left_start, left_end, left_body = body_block(lines, "left_base_link")
    right_start, right_end, right_body = body_block(lines, "right_base_link")

    hand_meshes = {match.group(1) for line in left_body + right_body for match in re.finditer(r'mesh="([^"]+)"', line)}

    _, _, contact_lines = section(lines, "contact")
    _, _, equality_lines = section(lines, "equality")
    _, _, actuator_lines = section(lines, "actuator")
    _, _, sensor_lines = section(lines, "sensor")

    hand_contacts = [line for line in contact_lines[1:-1] if is_hand_reference(line)]
    hand_equalities = [line for line in equality_lines[1:-1] if is_hand_reference(line)]
    hand_actuators = [line for line in actuator_lines[1:-1] if is_hand_reference(line)]
    hand_sensors = [line for line in sensor_lines[1:-1] if is_hand_reference(line)]

    hand_assets = []
    for line in lines:
        match = re.search(r'<mesh name="([^"]+)"', line)
        if match and match.group(1) in hand_meshes:
            hand_assets.append(line)

    indent = "    "
    # The right-hand subtree uses neutral names in the child model and receives
    # its public ``right_`` namespace when attached.  This avoids MuJoCo copying
    # the same globally-named mesh assets twice while preserving all names seen
    # by the existing controllers in the compiled parent model.
    neutral_right_body = [line.replace("right_", "") for line in right_body]
    neutral_hand_assets = [
        line.replace('name="right_', 'name="') if 'name="right_' in line else line for line in hand_assets
    ]
    neutral_hand_contacts = [line.replace("right_", "") if 'name="right_' in line else line for line in hand_contacts]
    neutral_hand_equalities = [
        line.replace("right_", "") if 'name="mimic_right_' in line else line for line in hand_equalities
    ]
    neutral_hand_actuators = [line.replace("right_", "") if 'name="right_' in line else line for line in hand_actuators]
    neutral_hand_sensors = [line.replace("right_", "") if 'name="right_' in line else line for line in hand_sensors]

    hand_lines = [
        '<mujoco model="ftp_hands">\n',
        '  <compiler angle="radian" meshdir="assets" autolimits="true" fusestatic="false" />\n',
        "  <default>\n",
        '    <default class="ftp_hand">\n',
        '      <joint damping="0.01" armature="0.0001" frictionloss="0" />\n',
        "    </default>\n",
        "  </default>\n",
        "  <asset>\n",
        *["  " + line for line in neutral_hand_assets],
        "  </asset>\n",
        "  <worldbody>\n",
        *[indent + line.lstrip() if i == 0 else line for i, line in enumerate(left_body)],
        *[indent + line.lstrip() if i == 0 else line for i, line in enumerate(neutral_right_body)],
        "  </worldbody>\n",
        "  <contact>\n",
        *neutral_hand_contacts,
        "  </contact>\n",
        "  <equality>\n",
        *neutral_hand_equalities,
        "  </equality>\n",
        "  <actuator>\n",
        *neutral_hand_actuators,
        "  </actuator>\n",
        "  <sensor>\n",
        *neutral_hand_sensors,
        "  </sensor>\n",
        "</mujoco>\n",
    ]

    robot_lines: list[str] = []
    i = 0
    while i < len(lines):
        if i == left_start:
            robot_lines.append('                      <attach model="ftp_hands" body="left_base_link" prefix="" />\n')
            i = left_end
            continue
        if i == right_start:
            robot_lines.append('                      <attach model="ftp_hands" body="base_link" prefix="right_" />\n')
            i = right_end
            continue

        line = lines[i]
        mesh_match = re.search(r'<mesh name="([^"]+)"', line)
        if mesh_match and mesh_match.group(1) in hand_meshes:
            i += 1
            continue
        if '<default class="ftp_hand">' in line:
            i += 3
            continue
        if "<texture " in line or '<material name="groundplane"' in line:
            i += 1
            continue
        if "<light " in line or '<geom name="floor"' in line:
            i += 1
            continue
        if line.strip().startswith("<statistic"):
            i += 1
            continue
        if line.strip() == "<visual>":
            _, visual_end, _ = section(lines[i:], "visual")
            i += visual_end
            continue
        if is_hand_reference(line) and any(
            start <= i < end
            for start, end, _ in (
                section(lines, "contact"),
                section(lines, "equality"),
                section(lines, "actuator"),
                section(lines, "sensor"),
            )
        ):
            i += 1
            continue
        if line.startswith("<mujoco model="):
            line = '<mujoco model="h1_2_robot">\n'
        robot_lines.append(line)
        if line.strip() == "<asset>":
            robot_lines.append('    <model name="ftp_hands" file="ftp_hands.xml" />\n')
        i += 1

    (MODEL_DIR / "ftp_hands.xml").write_text("".join(hand_lines), encoding="utf-8")
    (MODEL_DIR / "h1_2_robot.xml").write_text("".join(robot_lines), encoding="utf-8")


if __name__ == "__main__":
    main()

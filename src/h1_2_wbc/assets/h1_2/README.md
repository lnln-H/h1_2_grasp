# Unified floating H1-2 with Inspire FTP Hand

The unchanged official `h1_2_with_FTP_hand.urdf` is pinned to revision
`c0b722ba32084e2d75305014fdcc33b1d907ec4a`. `source.json` records its checksum and
all 88 official mesh blob hashes.

- `body.xml`: body and arms, 27 active joints, `floating_base_joint`, and
  `left_hand_mount`/`right_hand_mount` frames at the official wrist transforms.
  It also mounts the project-provided D345I wrist supports on both wrists; the
  left support geometry is a mirror of the right one. Wrist cameras
  live on the hand submodels' `left_base_link` / `right_base_link` frames.
- `left_hand.xml`, `right_hand.xml`: neutral palm-rooted submodels named
  `left_base_link` / `right_base_link`. Each has six motors, six passive joints
  and six native joint equalities. All child frames follow the official URDF.
- `defaults.xml`: named, explicit shared classes for joints, visuals, contacts
  and mimic constraints. No global anonymous default is used for joint behavior.
- `scene.xml`: environment only, with a `robot_mount` frame. Load through
  `h1_2_wbc.models.load_table_scene()` to assemble the same robot into it.

`robot_spec()` attaches both hands to body frames with MjSpec. `load_robot()`
compiles directly. `robot_xml_path()` exports the same assembly under
`outputs/models/h1_2.xml` for Newton or viewers; it is invalidated by source,
assembly-code and asset-path changes. No flattened robot copy is kept in assets.

## Explicit simulator defaults

| Class | damping | armature | frictionloss |
| --- | --- | --- | --- |
| `robot_joint` | 1 | 0.1 | 0.2 |
| `hand_joint` | 0.1 | 0.01 | 0 |

Physics: 0.002 s, implicitfast, elliptic friction, impratio 10. Contact defaults:
condim 4, friction `2.5 0.01 0.001`, solref `0.004 1`, solimp `0.95 0.99 0.001`.
Motor effort caps match the URDF, including +/-10 N m for each hand actuator.
The torso collision box has half-size `[0.12, 0.16, 0.28]` m and center
`[0, 0, 0.25]` m. Mass, COM and inertia are unaffected by collision simplification.

```bash
uv run python -m h1_2_wbc.envs.build_robot output_dir=/tmp/h1-sources
uv run python -m experiments.verify_model
uv run h1-build-model
uv run python -m experiments.newton_grasp
```

The generator writes XML only; provide `meshes/` in an alternative output folder
if compiling that copy. To regenerate package sources, explicitly use
`output_dir=src/h1_2_wbc/assets/h1_2`.


## Hand mass correction

Runtime left/right hand XMLs each total 0.790 kg, following the manufacturer's
790 ± 10 g specification. The original URDF remains the provenance reference.
Finger and sensor masses are retained; palm mass is 0.53436 kg and its inertia
is scaled by the palm mass ratio. COM positions remain model estimates.
See ../ASSET_SOURCE.md for the source and assumptions.

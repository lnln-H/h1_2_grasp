# Split H1_2 descriptions

Split from the unchanged upstream `../h1_2.xml` and `../h1_2.urdf`.
Hand geometry and transmission relations are maintained in the hand XML files.
Shared parameters live in `../../mujoco_defaults.xml`, included by each model.
The complete H1_2 and grasp scenes attach these same submodels directly; no generation scripts are required.

`left_hand` and `right_hand` are palm-rooted models with 12 physical finger joints,
6 active joints, and 6 coupled followers each.
`h1_2_without_hands` retains the 27 body joints, including both wrist joints.
The MJCF body model also retains the original floating base. Meshes are shared
with `../meshes`. Palm and wrist-only inertias come from the upstream URDF.
URDF mimic tags are preserved. MJCF translates them into 6 joint equality
constraints and provides position servos only for the 6 active joints. Four finger
followers have a 1:1 ratio; thumb intermediate/distal follow thumb pitch with
ratios 1.6/2.4. Active limits include follower limits (thumb pitch: 0 to 0.5 rad).
MuJoCo ignores mimic tags when importing URDF; load the MJCF for coupled physics.

Named default classes define collision settings, damping, and servo parameters:
`inspire_hand`, `inspire_active`, `inspire_visual`, and `inspire_collision`.
The grasp environment also inherits the shared `grasp_contact` settings.
Its root is at the local origin with no mocap flag. The grasp scene attaches it
to a dynamic wrist mount welded to a mocap target; the humanoid attaches it to
a wrist mounting frame. Contact response uses a 4-ms time constant; the shared
hand uses a 2-ms timestep (500 Hz) and 4-ms joint transmission time constants.

See [hand grasp documentation](../../../../../docs/hand_grasp.md) for frame conventions, scene inclusion, interaction,
pose export, and validation. Source provenance remains in [asset provenance](../../ASSET_SOURCE.md).

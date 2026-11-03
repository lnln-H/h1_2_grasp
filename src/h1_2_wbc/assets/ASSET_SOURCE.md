# H1-2 + Inspire FTP Hand provenance

- Official repository: https://github.com/unitreerobotics/unitree_ros
- File: `robots/h1_2_description/h1_2_with_FTP_hand.urdf`
- Pinned commit: `c0b722ba32084e2d75305014fdcc33b1d907ec4a` (`add h1_2_with_FTP_hand`).
- Local original: `h1_2/h1_2_with_FTP_hand.urdf`, unchanged bytes.
- All 88 mesh blobs match this official revision; hashes are in `h1_2/source.json`.
- Hand designation: Inspire FTP Hand.

The `right_d345i_support.stl` / `left_d345i_support.stl` wrist-support accessories
are project additions; the left one is a mirror of the right across the y axis.
MuJoCo `wrist_camera` / `left_wrist_camera` sensors are mounted on the right and
left palm `base_link` frames; they add no collision or rendered geometry.

The official FTP URDF already specifies a 23.789 kg torso and a 3.02266 kg base
link for each hand. These official values are retained. Total mass is 79.5406 kg.

`h1_2_wbc.envs.build_robot` preserves all 92 link frames, masses, COMs and inertia
tensors, 51 revolute joints, position/effort limits, axes and 12 mimic relations.
URDF velocity limits are retained as joint user metadata. The pelvis is floating.
Only torso collision is simplified to a box; its inertia remains unchanged.

Simulator damping/armature/frictionloss are explicit shared classes, avoiding
attachment-dependent inheritance. Motor effort limits exactly match the URDF,
including 10 N m per active hand joint. Old ordinary-Inspire and separately
edited FTP variants are removed. Assembly exports are writable caches, not a
second authoritative robot asset.

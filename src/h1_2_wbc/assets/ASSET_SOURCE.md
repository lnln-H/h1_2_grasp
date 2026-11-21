# H1-2 + Inspire FTP Hand provenance

## Standing policy

`standing/policy.onnx` is an unchanged copy of `policy_model_8287.onnx` from
`/home/lnln/sim/h1_2_policy_8287_nominal`, exported from `model_8287.pt` in
`2026-11-17_23-13-53_walking_v2_resume_stage1_500m_stage2_500m`.
SHA256: `a97387273a78888e6716444cc782490b2aeebb89a738fd5c3ed8ad74685392e4`.
Its metadata and export configuration are kept in `standing/metadata.json` and
`standing/policy_model_8287.yaml`.
See `standing/README.md` for the 339-observation/12-action deployment interface.

## Robot and hands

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
link for each hand. Those original URDF values sum to 3.2783 kg per hand.
The runtime hand XMLs now use 0.790 kg per hand, matching Inspire's published
790 ± 10 g specification on the original RH56DFTP product URL:
https://www.inspire-robots.com/dexterous%20hands/rh56dftp-series/
(The current page labels the product RH56E2.)

The existing finger/sensor masses total 0.25564 kg per hand and are retained.
Palm-root mass is corrected from 3.02266 kg to 0.53436 kg. Its inertia tensor
is multiplied by 0.53436 / 3.02266, assuming unchanged palm geometry and
mass distribution. Link COM positions are retained estimates, not measured
manufacturer COM data. Cameras and supports have no separately measured
payload mass in this model. The original URDF remains an unchanged provenance
reference; simulation uses the corrected left_hand.xml/right_hand.xml.
Whole-robot mass is consequently 74.5640 kg before other scene payloads.

`h1_2_wbc.envs.build_robot` preserves the 92 link frames and the source COMs; hand mass/inertia
corrections are described above. It preserves 51 revolute joints, position/effort limits, axes and 12 mimic relations.
URDF velocity limits are retained as joint user metadata. The pelvis is floating.
Only torso collision is simplified to a box; its inertia remains unchanged.

Simulator damping/armature/frictionloss are explicit shared classes, avoiding
attachment-dependent inheritance. Motor effort limits exactly match the URDF,
including 10 N m per active hand joint. Old ordinary-Inspire and separately
edited FTP variants are removed. Assembly exports are writable caches, not a
second authoritative robot asset.

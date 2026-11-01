# H1_2 asset provenance

- Local models: `h1_2/` (Inspire) and `h1_2_ftp/` (FTP), inside the `h1_2_wbc` package.
- Upstream: https://github.com/unitreerobotics/unitree_rl_gym
- Upstream path: `resources/robots/h1_2`
- Commit: `276801e46c5d433564f24658bac64f254b7d2d4b`
- Retrieved: 2026-10-23

The upstream repository did not expose a license file in the checked-out tree at retrieval time. Before redistribution or commercial use, verify the current upstream terms and Unitree's applicable model-asset terms.


## Local model changes (2026-10-30)

The meshes retain the upstream geometry. The complete `h1_2.xml` now attaches
`split/left_hand.xml` and `split/right_hand.xml`, also used by the grasp editor.
These palm-rooted submodels provide six active joints, six URDF-derived mimic
constraints, collision settings, and position servos per hand. Wrist and palm
inertias are separated. Thumb pitch limits in the complete and split URDFs are
aligned with follower limits (0 to 0.5 radians). `scene.xml` now displays the
complete robot instead of the historical 12-DOF model. Historical reduced
variants and meshes not referenced by retained XML/URDF files have been removed.

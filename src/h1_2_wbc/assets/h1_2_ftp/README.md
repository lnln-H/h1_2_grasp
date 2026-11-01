# H1_2 + FTP hand MJCF layout

The model is split into three layers:

- `ftp_hands.xml`: both FTP dexterous hands, including hand meshes, finger joints,
  mimic constraints, actuators, and joint sensors.
- `h1_2_robot.xml`: the H1_2 body and arms. It attaches the left and right hand
  subtrees at the corresponding wrist-yaw bodies.
- `scene.xml`: the runnable manipulation scene. It includes the assembled robot
  and adds lighting, a ground plane, a fixed table, and a dynamic grasp block.
- `scene_h1_2_with_FTP_hand.xml`: the legacy flattened compatibility model.
  Newton 1.8 does not expand MuJoCo `attach` elements, so the Newton dynamics
  environments load this file until its MJCF importer supports attachments.

Open the complete scene with:

```bash
uv run mjpython -m mujoco.viewer \
  --mjcf src/h1_2_wbc/assets/h1_2_ftp/scene.xml
```

The generated public body and joint names remain unchanged (for example,
`right_palm_force_sensor` and `right_thumb_1_joint`), so the Python controllers
can use the split model without remapping names.

The one-off split script has been removed. Maintain the modular sources and the
Newton-compatible flattened model together when changing the robot.

On Linux/Windows, use `uv run python` instead of `uv run mjpython`.
The default taught grasp is `src/h1_2_wbc/assets/grasp_poses/right_ftp_table_grasp.json`.
Run the Newton experiment with `uv run --extra newton python -m experiments.newton_grasp`.

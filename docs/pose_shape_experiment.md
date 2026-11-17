# FoundationPose 物块尺寸和观察姿态对照

本实验只接收第一条可信的 FoundationPose 位姿，不执行抓取。
`POSE_RECEIVED`、`success: true` 仅表示收到位姿，不代表位姿准确或抓取成功。
不要用新尺寸物块直接执行旧抓取模板：模板尺寸和接触几何不匹配。

固定随机种子、XY 区域和 yaw，可分别以原尺寸 75×160×70 mm 和
实验尺寸 75×160×50 mm 运行。实验尺寸只改生成的场景文件，网格使用
`assets/foundationpose/grasp_block_75x160x50.obj`；常规场景和模型未被覆盖。
`perception.pose_tracker.upright_symmetric_cuboid=false` 关闭归一化与
倾斜重试，记录未经这一层处理的首次可信姿态。

历史实验记录（对应输出已清理）：

- `outputs/pose_shape_original_2026/episodes.json` 和
  `outputs/pose_shape_rectangular_2026/episodes.json`：种子 2026，配对 10 次。
- `outputs/pose_shape_original_2027/episodes.json` 和
  `outputs/pose_shape_rectangular_2027/episodes.json`：种子 2027，配对 10 次。
- `outputs/pose_low_camera_truth_2026` 与 `outputs/pose_high_camera_truth_2026`：
  相同 10 个原尺寸样本，分别比较 1.35 m 与 1.50 m 观察高度；每次保存同帧真值。
- `outputs/pose_shape_60mm_truth_2026`：只把高度从 70 mm 改为 60 mm，
  与 `pose_low_camera_truth_2026` 同一组位置、朝向及 1.35 m 观察高度。
- `outputs/pose_high_fullregion_truth_2027`：使用新的 1.50 m 默认观察高度，
  在原始完整随机范围运行 10 次，记录同帧真值。
- `outputs/pose_shape_capture_matched_truth_2027`：低位碰翻物体的 4 个复现样本。

在激活 Newton ROS 环境后，可以查看任意配对结果：

```bash
python scripts/analyze_pose_shape.py \
  /path/to/low/episodes.json \
  /path/to/high/episodes.json
```

分析脚本检查配对的初始 XY 和朝向，按无纹理长方体的三个 180° 离散
对称计算姿态误差。`pose_debug_NNN/pose.json` 中的
`simulation_truth_at_capture` 与估计结果使用相同图像时间戳；
`rgb.png`、`depth_m.npy`、`pose_overlay.png` 是对应的 RGB、米制深度和
估计模型投影。仿真真值只用于诊断，不被输入 FoundationPose 或控制器。

尺寸两组的早期结果没有同帧真值记录，因此“相对于初始姿态有 90° 侧翻”
不能直接等同于模型误差：物体可能被观察动作碰翻。两个物体高度不同
也改变了物体中心、相机距离及与手的碰撞关系，不能将组间差异全部归因
于近方形面的辨识度。样本数有限，不能据此保证其他视角或物体的表现。

随机种子 2026 的同帧 10 样本对照中，70 mm 原物块有 1 次同帧旋转误差
约 89.7°，60 mm 版本 0 次超过 30°。同一随机样本下相机高度调整为
1.50 m 后，原物块也没有超过 30° 的旋转误差，10 次都未移动超过 5 mm。
另一个 2027 复现样本在 1.35 m 观察中被手碰翻、推移约 71 mm；同帧
FoundationPose 的旋转误差约 0.68°、位置误差约 2.5 mm。它并非视觉
误判。将相机升至 1.50 m 后，该物块未发生同样的位移和侧翻。

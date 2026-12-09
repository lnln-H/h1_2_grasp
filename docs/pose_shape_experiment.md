# FoundationPose 位姿与尺寸对照

此实验只接收第一条可信位姿，不执行抓取；`POSE_RECEIVED` / `success=true` 表示收到位姿，不表示精度或抓牢。
物理抓取成功率使用[仿真主流程](simulation.md)。

## 参数

在仿真终端的 Python 命令中选择 `--config-name fixed_grasp_foundationpose` 并加：

| 参数 | 作用 |
| --- | --- |
| `+task.pose_only=true` | 只获取位姿 |
| `object_asset=grasp_block` | 75×160×70 mm 原物块 |
| `object_asset=grasp_block_50` / `grasp_block_60` | 50 / 60 mm 高度对照 |
| `perception.pose_tracker.upright_symmetric_cuboid=false` | 不做上下等价姿态归一化，记录原始可信结果 |

对照时保持 seed、XY/yaw 区域、观察位、轮数与时间上限一致，只改变要研究的因素。
场景、识别尺寸和网格从[物体目录](../assets/objects/README.md)派生；新尺寸不直接执行旧抓姿。

## 结果

`episodes.json` 保存逐轮结果；`pose_debug_NNN/pose.json` 的 `simulation_truth_at_capture` 为同帧真值，配套 `rgb.png`、`depth_m.npy`、`pose_overlay.png`。
`python scripts/analyze_pose_shape.py 第一组/episodes.json 第二组/episodes.json` 可分析配对数据。

误差按无纹理长方体的 180° 对称性计算。没有同帧真值的早期输出不能区分视觉错误与观察动作碰翻物体；少量历史样本不用于保证当前表现。历史实验路径和长日志不再列入启动说明。

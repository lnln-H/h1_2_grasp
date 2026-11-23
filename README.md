# H1-2 操作项目

Unitree H1-2 + Inspire FTP Hand 的真机抓取、Newton 仿真、手眼标定和只读可视化。
所有项目修改都在本仓库；`../sairol_ws/src/humanoid_bridge` 保持原始基线 `fdf89e9`。

## 从这里开始

| 需要做什么 | 唯一操作手册 |
| --- | --- |
| 启动真机、相机、识别器和抓取程序 | [真机使用手册](deployment/README.md) |
| 编译项目 bridge 副本、恢复 ROS 环境 | [Bridge 构建](deployment/bridge/README.md) |
| 运行固定基座或站立仿真、统计结果 | [仿真运行手册](docs/simulation.md) |
| 采集标定图像、求解外参、生成点位 | [手眼标定](docs/hand_eye.md) |
| 调整灵巧手和保存抓姿 | [手部调姿](docs/hand_grasp.md) |
| 使用纸盒模型及专用抓姿配置 | [纸盒说明](docs/paperbox_grasp.md) |
| 对比物块尺寸与观察姿态 | [位姿对照实验](docs/pose_shape_experiment.md) |
| 显示机器人、相机、雷达和目标 | [查看器手册](visualization/README.md) |
| 找代码、了解模块关系 | [代码架构](docs/architecture.md) |

## 目录

```text
deployment/           真机入口、ROS环境、相机及标定采集
experiments/          抓取和开关的薄仿真启动入口
src/h1_2_wbc/         共享模型、任务状态机、IK、控制、感知和仿真运行器
scripts/             独立编辑、分析、标定与 IK 绘图工具
config/              Hydra 仿真配置
grasp_poses/          与物体几何对应的抓姿模板
visualization/       独立只读查看器
outputs/             运行输出和本地历史数据，不随代码清理
```

固定骨盆的四目标 IK 绘图入口为 `scripts/test_pelvis_ik.py`，不加载下肢策略或下发真机命令。
配置字段与覆盖方法见 [配置说明](config/README.md)。
普通 Newton 环境的安装方式：

```bash
uv sync --python 3.12 --extra newton --extra vision
```

ROS/Pixi 环境按操作手册加载，不对其执行会移除 Conda 包的精确 `uv sync`。
资产来源见 [来源说明](src/h1_2_wbc/assets/ASSET_SOURCE.md)，下肢策略接口见
[策略说明](src/h1_2_wbc/assets/standing/README.md)。

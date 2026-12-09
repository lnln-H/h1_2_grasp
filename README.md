# H1-2 操作项目

Unitree H1-2＋Inspire FTP Hand 的抓取、仿真、手眼标定与只读可视化。真机和仿真通过各自适配器调用同一套抓取状态机、运动规划和 IK。

## 当前真机部署：PC3 / PC5

| 设备 | 地址 | 职责与入口 |
| --- | --- | --- |
| PC3 | `192.168.123.163` | 外部原 bridge、站立/遥控/抓取；`realworld/deployment/pc3.launch.py` |
| PC5 | `192.168.123.165` | 右腕/头部/左腕相机、Inspire、Livox、FoundationPose/SAM2；`realworld/deployment/pc5.launch.py` |
| 控制电脑 | 按现场网卡配置 | 对时、SSH 操作和只读查看器；`bash realworld/deployment/laptop.sh viewer` |

日常操作统一按 **[PC3 / PC5 tmux 启停流程](realworld/deployment/DAILY_STARTUP_TMUX.md)** 执行：两机对时 → PC5 → PC3 → 查看器；结束时先停控并退出 PC3，再退出 PC5。真机统一 ROS domain 0 / CycloneDDS；仿真使用独立终端和 domain 25。

PC3 总入口调用原真机入口 `realworld/grasp/run.sh`，默认 IK 为 `solve_then_interpolate`；当前真机调参允许腰 yaw 参与 IK。PC5 识别默认使用 `torch` 后端和 `POSE_TRACKER_SAM2_COMPILED=0`，复用已有环境、权重与驱动。

以上是当前部署分工和入口，不代表两机实流与带电抓取已完成验收。已有安装结果与待验证项见[机载部署记录](realworld/deployment/ONBOARD_DEPLOYMENT.md)。旧控制电脑＋PC4 流程仅保留在[历史说明](realworld/deployment/history/LAPTOP_PC4_STARTUP_20261127.md)。

## 按任务查阅

| 操作 | 文档 |
| --- | --- |
| 真机启动、参数与部署状态 | [真机运行](realworld/README.md) · [部署导航](realworld/deployment/README.md) |
| 新 IK＋FoundationPose 固定骨盆/站立仿真、成功率统计 | [仿真运行](docs/simulation.md) |
| 纸盒抓姿调整与保存 | [手部调姿](docs/hand_grasp.md) |
| 真机示教与物块抓取 | [真机抓取接口](realworld/grasp/README.md) |
| 相机采集与外参求解 | [手眼标定](docs/hand_eye.md) |
| 只读显示机器人和传感器 | [查看器](realworld/visualization/README.md) |
| 纸盒尺寸、位姿实验 | [纸盒](docs/paperbox_grasp.md) · [位姿对照](docs/pose_shape_experiment.md) |
| 找代码、改参数 | [代码架构](docs/architecture.md) · [配置](config/README.md) · [真机抓取调参](docs/grasp_tuning.md) |

## 代码架构

共同流程为：平台观测 → `TaskState` → `tasks/grasp/GraspTask` → 共同运动与 IK → 平台命令接口。抓取阶段只在共同任务中维护；真机适配不推进仿真物理。

| 目录 | 职责 |
| --- | --- |
| `src/h1_2_wbc/tasks/` | 共同任务生命周期、观测契约与抓取状态机 |
| `src/h1_2_wbc/planning/`、`kinematics/`、`control/` | 运动插补、抓姿排序、路径规划、IK、PD 与腿部策略推理 |
| `src/h1_2_wbc/model_builders/`、`assets/` | 模型装配、机器人、场景与策略资源 |
| `src/h1_2_wbc/perception/` | 共同位姿几何和手眼标定算法 |
| `src/h1_2_wbc/simulation/` | 物理推进、采样、评估、相机、运行循环和显示适配 |
| `realworld/` | 真机观测与命令接口、硬件配置、相机、标定采集、查看器和部署 |
| `experiments/` | 抓取和开关仿真薄入口 |
| `scripts/` | 抓姿编辑、离线标定、IK 和分析工具 |
| `config/` | 共同任务 profile、IK 与仿真参数 |
| `assets/objects/`、`grasp_poses/` | [物体主配置](assets/objects/README.md)与抓姿模板 |
| `tests/` | 离线回归测试 |
| `outputs/` | 运行结果、生成资源及需保留的标定会话 |

更多子模块见[实现库说明](src/h1_2_wbc/README.md)。原 `deployment/` 和顶层 `visualization/` 已迁入 `realworld/`；原通用目录中的仿真实现已集中到 `simulation/`。

## 外部依赖与运行环境

本仓库位于 `/home/lnln/sim/newton_h1_2_scene`；父目录 `sim/` 是工作区，包含独立依赖和交付资产。

| 位置 | 用途 |
| --- | --- |
| `../sairol_ws/` | 外部 bridge 工作空间；源码基线 `fdf89e9`，本项目不复制 C++ 源码、补丁或构建器 |
| `/home/lnln/pose_tracker_ros2` | 独立视觉仓库，提供识别节点及 `pose_tracker_msgs` 接口 |
| `/home/lnln/pose-tracker-weights` | 控制电脑识别权重；PC5 使用其已有 tracker cache |
| `../h1_2_policy_*_nominal/` | 策略来源包；当前运行使用项目内绑定的 15919 策略 |
| `../deployment_packages/` | 离线交付与恢复资产，独立于日常源码 |

当前策略为 `assets/standing/policy_model_15919.onnx`（相对 `src/h1_2_wbc/`），输入 339 维、输出 12 腿关节、50 Hz；来源和绑定参数见[资产来源](src/h1_2_wbc/assets/ASSET_SOURCE.md)。外部 bridge 保持独立，已有现场参数差异不在本项目清理时回退。

日常复用已有环境。PC3 使用 `h1_control`，PC5 驱动使用 `ros2_humble`、识别使用 `pose_tracker`；控制电脑复用现有 Pixi 环境。路径覆盖见[环境加载](realworld/env/README.md)。普通非 ROS 环境首次安装可用：

```bash
uv sync --python 3.12 --extra newton --extra vision
```

已有 Pixi / ROS 环境按[仿真手册](docs/simulation.md)加载；不要在其中执行精确 `uv sync`，以免移除 Conda 管理的 ROS 包。

## 配置与数据保留

- 物体尺寸以 `assets/objects/` 为准；共同任务和仿真参数在 `config/`。
- 真机硬件、话题与标定在 `realworld/grasp/config*.yaml`；真机微调在 `tuning*.yaml`，不由仿真加载。
- 加载器会自动叠加同名 `*_taught.yaml`；这些覆盖及其引用的 `taught/pair_*.json` 是有效运行输入，需成套保留。
- `outputs/hand_eye_real/` 保存原始标定图像与结果；当前配置记录的来源为 `session_01/result.json`。不能将整个 `outputs/` 当作缓存清空。
- `.pixi/`、`.venv/`、外部工作空间 `install/` 和查看器模型属于现有运行依赖，清理历史输出时保留。

启动命令、遥控使能和停止顺序以当前真机手册为准；离线测试不替代实机验收。

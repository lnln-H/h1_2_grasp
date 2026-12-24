# H1-2 抓取与导航

面向 Unitree H1-2 和 Inspire FTP 手的抓取、直线导航与仿真项目。真机和仿真共享抓取状态机、运动规划与 IK；真机通过适配器接入机器人反馈、相机和硬件命令。

## 功能

- **抓取与示教**：任务目录管理物体、相机、姿态和调参；支持 `stand`、`teach`、`grasp` 三种控制模式。
- **视觉识别**：PC5 运行 SAM2 和 FoundationPose；笔记本负责人工框选及只读可视化。
- **建图与直线导航**：PC5 使用 MID-360、LIO-SAM 建图和定位；笔记本地图选点，控制机执行直线导航。
- **仿真**：通过 Newton / MuJoCo 运行共同抓取任务，支持场景采样、抓姿调试和可视化。

当前真机抓取为 `attempt_only`：运动、手指实测到位及模型几何检查已关闭，`HOLD_UNVERIFIED` 表示抓取结果待验证。直线导航不检测障碍物；三机联调、真机抓取和导航尚待现场验证。

## 系统分工

| 设备 | 作用 |
| --- | --- |
| 控制机（现有 PC3；新机器人对应 PC4） | 外部 bridge、站立策略、示教、抓取和可选直线导航 |
| PC5 | 相机、灵巧手、MID-360、识别和定位 |
| 笔记本 | 对时、人工框选、地图选点和只读查看器 |

## 开始使用

1. 准备控制机 ROS / `h1_control` 环境、外部 bridge 和 tracker 消息接口；PC5 准备驱动、`pose_tracker` 环境、识别权重及建图定位依赖。详见[环境](realworld/env/README.md)、[部署](realworld/deployment/README.md)和[地图与导航](realworld/localization/README.md)。
2. 在控制机选择 `realworld/grasp/tasks/<任务>/`，按实际机器人核对相机、手眼标定和示教姿态。示教与抓取使用同一任务目录。
3. 按[日常启停](realworld/deployment/DAILY_STARTUP_TMUX.md)完成对时，启动 PC5 硬件和识别、控制机运控与笔记本窗口。新机器人控制机的地址、网卡和路径以现场配置为准。
4. 需要导航时按[地图与导航](realworld/localization/README.md)启动 PC5 定位并在笔记本选点；到点后现场确认停稳和目标位置，再触发抓取。

仅检查任务配置和模型时，在已准备好的控制环境执行：

```bash
cd /path/to/newton_h1_2_scene
bash realworld/grasp/run.sh --task-dir realworld/grasp/tasks/silver_block --check
```

`--check` 不初始化 ROS、不发送机器人命令。普通非 ROS 仿真环境可按 [仿真启动](docs/simulation.md)准备；已有 Pixi / ROS 环境继续使用现有环境。

## 文档

| 需求 | 入口 |
| --- | --- |
| 启动、遥控和停机 | [日常启停](realworld/deployment/DAILY_STARTUP_TMUX.md) |
| 示教、任务与控制 | [示教](realworld/grasp/TEACHING.md) · [任务配置](realworld/grasp/tasks/README.md) · [控制逻辑](realworld/grasp/CONTROL.md) |
| 相机、识别和查看器 | [视觉链路](realworld/grasp/PERCEPTION.md) · [手眼标定](docs/hand_eye.md) · [查看器](realworld/visualization/README.md) |
| PC5 建图、定位和导航 | [地图与导航](realworld/localization/README.md) |
| 安装、环境与系统分工 | [部署](realworld/deployment/README.md) · [环境](realworld/env/README.md) · [系统架构](realworld/deployment/ARCHITECTURE.md) |
| 仿真与代码 | [仿真启动](docs/simulation.md) · [代码架构](docs/architecture.md) · [配置](config/README.md) |

## 目录

```text
realworld/                真机控制、设备、定位、标定与部署
src/h1_2_wbc/tasks/grasp/ 真机与仿真共用的抓取阶段
src/h1_2_wbc/             规划、IK、策略、模型与仿真适配
config/                   共同任务与仿真配置
assets/objects/           物体配置与资产
experiments/、scripts/    仿真入口与辅助工具
docs/                     仿真、标定与代码说明
```

bridge 和 `pose_tracker_ros2` 是外部依赖。真机默认从外部 bridge 工作空间加载接口和关节配置，可通过 `H1_BRIDGE_WORKSPACE` 选择其他已构建工作空间。`task.yaml` 内默认策略为 15919；[日常启动示例](realworld/deployment/DAILY_STARTUP_TMUX.md)显式选择 23551。策略参数以实际任务、launch 参数和启动日志为准。

任务目录的 `tuning_taught*.yaml` 及引用的 `taught/` 姿态文件、`outputs/hand_eye_real/` 的原始标定数据、已有 Python 环境和外部工作空间均是运行或恢复资产，请按需要保留。

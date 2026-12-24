# 真机系统架构

本文描述当前代码路径；日常步骤见 [启动与停止](DAILY_STARTUP_TMUX.md)。代码已做离线检查，三机通讯、现场设备和真实抓取仍需部署后验证。

```text
PC3                                        PC5
pc3.launch.py                              pc5_drivers.launch.py
  外部 H1_2 bridge                           相机、Inspire、Livox
  run.sh → stand / teach / grasp           pc5_foundationpose.launch.py
    站立策略、遥控、实测反馈                 SAM2 → FoundationPose
    task.yaml / 示教姿态                    ID → 本地 mesh 清单
    RemotePrompt ── ID / 请求 ───────────→ fp_box_coordinator → AddObject / Prompt
                         Laptop 画框 ─────→ ↑（框直接发到 PC5）
                                            本地缓存成功的框
    ←──────────── 物体位姿 ────────────────┘
    实测快照 → RealTaskAdapter → 共用 GraspTask → 限速命令
```

## 进程和职责

| 模块 | 职责与入口 | 文档 |
| --- | --- | --- |
| PC3 外部 bridge | 身体反馈、控制服务、机器人命令；由已有工作空间提供 | [环境](../env/README.md) |
| PC3 控制 | 站立策略、遥控器门控、硬件命令、任务线程 | [运控逻辑](../grasp/CONTROL.md) |
| 示教 | 记录物体相对预抓取/抓取姿态，保存至任务目录 | [示教逻辑](../grasp/TEACHING.md) |
| 任务目录 | 物体 ID、资产、真机配置及示教姿态 | [任务目录](../grasp/tasks/README.md) |
| 共用任务 | 观察、选姿、运动、闭合、抬升、收尾 | [共同抓取任务](../../src/h1_2_wbc/tasks/grasp/README.md) |
| PC5 硬件 | 右腕/头相机、手、可选雷达 | [环境和硬件](../env/README.md) |
| PC5 建图和定位 | 外部 LIO-SAM 负责建图与里程计，独立节点对齐历史地图，仅发布雷达位姿 | [地图流程](../localization/README.md) |
| 直线导航 | Laptop 地图选点，PC3 的 stand/grasp 模式读取 `realworld/localization/navigation.yaml` 并可选接入直线控制；导航结束后人工触发共同抓取，不检测障碍 | [地图与导航](../localization/README.md#直线导航未完成真机验证) |
| PC5 识别及 Laptop | PC5 做 SAM2 和位姿估计；Laptop 框选 | [视觉链路](../grasp/PERCEPTION.md) |

PC3 三种模式仅为 `stand`、`teach`、`grasp`。默认 `grasp` 和纸盒任务；`teach` 与 `grasp` 加载所选任务。`stand` 加 `--stand-only`；`teach` 由 `run.sh --pose-debug` 路由。任务类型目前只有抓取，新的物体用数据区分，不增加顶层模式。

PC5 两个分离 launch 的配置加载和 ROS/DDS 环境共用 `deployment_config.py`；驱动与识别进程仍分别启动和停止。

## 配置与数据边界

`realworld/grasp/tasks/<任务>/task.yaml` 选择 `object_id`（识别 ID）和 `object_asset`（共同模型资产）；`tuning.yaml` 配置真机行为；示教完成后 `tuning_taught.yaml` 指向本任务姿态对。PC5 的 `config/pc5_tracker.yaml` 单独维护 ID 与本机 mesh 映射；mesh 路径不会由 Laptop 或任务文件传给 PC5。启动时 PC5 当前会加载清单中的所有 mesh，任意缺失均可能影响识别进程启动。新物体还需要共同资产定义。

`real_grasp.py` 持有控制循环和任务 worker；`task_adapter.py` 将快照转换成共同任务输入及输出。视觉估计按图像时间匹配机器人关节历史，使用手眼标定和右脚锚定任务坐标。私有 MuJoCo 模型用于 FK、IK 与动力学计算，不代表真实接触或抓取成功。

## 维护边界

bridge 为外部依赖，选择其他安装通过 `H1_BRIDGE_WORKSPACE`。不要在原 bridge 中改代码或复制其 C++ 实现。任务完成、实际到位、视觉有效和停控是不同状态：当前任务为 `attempt_only`，不能把动作完成解释为抓取成功。`pc5.launch.py` 及旧 `--config` 直启/自动提示仍可能存在，属于兼容路径，不能替代上述日常入口。配置、接口或模式改动应同步更新相应模块文档和启动文档。

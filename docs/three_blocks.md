# 环境、仿真、控制器三个板块

沿用 `simulation_architecture.md` 的共享包与接口，将职责归为三个板块。这里是职责索引，不建立第二套平行实现，不改老师重构后的导入路径。

| 板块 | 代码位置 | 负责内容 |
| --- | --- | --- |
| **环境** | `src/h1_2_wbc/envs/`、`src/h1_2_wbc/assets/`、`config/scene/`、`config/simulation/` | XML 场景、机器人/双手资产、Gym 状态动作接口、Newton/MuJoCo 物理、接触和传感器采集 |
| **仿真** | `src/h1_2_wbc/runtime/`、`src/h1_2_wbc/apps/`、`experiments/verify_*.py`、`experiments/diagnose_switch.py` | 运行循环、Viewer、录制、日志、多次试验、诊断与验收 |
| **控制器** | `src/h1_2_wbc/controllers/`、`src/h1_2_wbc/tasks/`、`src/h1_2_wbc/kinematics/`、`src/h1_2_wbc/perception/`、`experiments/newton_switch.py`、`config/controller/`、`config/task/` | 环境侧 PD、任务侧 IK、RGB-D 识别、动作目标、阶段和成功/失败判定 |

环境侧 PD 仍属于环境执行链；任务侧 IK 和策略读取状态快照并返回关节目标，不持有求解器。仿真负责调度三者，不把窗口代码写进任务。

## 本次开关改动

- 环境板块：复用现有官方 FTP 手、完整 H1-2、墙面 XML 和手眼标定；模型与物理代码未改动。
- 控制器板块：`experiments/newton_switch.py` 增加侧方观察/撤手、实际到位检查和误差诊断；`config/task/switch.yaml` 保存任务参数；`config/controller/switch_pd.yaml` 提供开关专用低刚度 PD 和 IK 参数，不改变抓取默认配置。
- 仿真板块：`experiments/verify_switch.py` 验证 ON/OFF、偏移和目标不可见保护；`experiments/diagnose_switch.py` 保存跟踪误差及腕部图像；`config/switch.yaml` 选择配置；`开关控制.code-workspace` 内置 VS Code 启动项。两个原有验收加新增开关验收脚本只随源码发行，运行包保留两个任务及诊断入口。

运行方式、限制及实际结果见 [开发约定](switch_framework_plan.md) 和 [验收记录](switch_validation.md)。

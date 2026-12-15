# 真机抓取模块

真机抓取通过任务目录选择物体，和仿真共用 `src/h1_2_wbc/tasks/grasp/GraspTask`；PC3 只适配实际反馈、操作员门控及硬件命令。PC3 模式为 `stand`、`teach`、`grasp`；PC5 运行 SAM2 / FoundationPose，Laptop 提供框选窗口。

| 内容 | 文档 |
| --- | --- |
| 启动、遥控和停机 | [日常启停](../deployment/DAILY_STARTUP_TMUX.md) |
| 三机职责和数据流 | [系统架构](../deployment/ARCHITECTURE.md) |
| 控制门控和检查 | [PC3 运控](CONTROL.md) |
| 抓姿示教与保存 | [示教](TEACHING.md) |
| 物体注册、框选和位姿 | [视觉链路](PERCEPTION.md) |
| 任务配置与数据 | [任务目录与调参](tasks/README.md) |
| 共同抓取阶段 | [GraspTask](../../src/h1_2_wbc/tasks/grasp/README.md) |
| 旧入口及历史参数记录 | [历史抓取说明](../deployment/history/GRASP_LEGACY.md) |

当前任务为 `attempt_only`，达到 `HOLD_UNVERIFIED` 不表示已验证抓牢；三机联调和真机抓取尚需验证。旧 `--config` 及自动提示路径仍保留兼容，日常使用任务目录。具体运行参数以所选任务配置和启动日志为准。

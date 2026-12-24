# 真机运行

PC3 负责外部 bridge、站立、示教和抓取；PC5 运行硬件驱动、SAM2 与 FoundationPose；Laptop 负责对时、人工框选和只读查看。当前实现尚需三机联调和真机抓取验证。

| 需求 | 文档 |
| --- | --- |
| 对时、启动、遥控、示教保存和停控 | [日常启停](deployment/DAILY_STARTUP_TMUX.md) |
| 三机分工、数据流及模块索引 | [系统架构](deployment/ARCHITECTURE.md) |
| 任务配置、示教数据和调参 | [抓取任务](grasp/tasks/README.md) |
| 控制模式、遥控门控和运行检查 | [控制逻辑](grasp/CONTROL.md) |
| 记录物体、预抓取位和抓取位 | [姿态示教](grasp/TEACHING.md) |
| 识别、人工框选和物体位姿 | [视觉链路](grasp/PERCEPTION.md) |
| 真机与仿真共用抓取阶段 | [共同抓取任务](../src/h1_2_wbc/tasks/grasp/README.md) |
| 设备环境与外部 bridge | [环境加载](env/README.md) |
| 部署配置与新机安装 | [部署导航](deployment/README.md) |
| 雷达建图、定位和直线导航 | [地图与导航](localization/README.md) |
| 手眼标定和只读查看器 | [手眼标定](../docs/hand_eye.md) · [查看器](visualization/README.md) |

当前任务为 `attempt_only`，`HOLD_UNVERIFIED` 表示抓取结果尚未验证；运行时以任务配置和现场状态为准。bridge 是外部依赖，手眼原始会话及任务示教数据须保留。

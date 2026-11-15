# 开关点击：仿真真值基线

本阶段先验证完整 H1-2 + 因时 FTP 手的运动、控制与实际接触。暂不接入 ROS 2、FoundationPose；默认 `task.position_source=sim`，可切回 `vision`。

## 沿用现有架构

- 环境：`envs/workbench.py` 从已同步的物理状态计算面板前表面中心、外法向、上方向和实际挡位，作为 `WorkbenchState.switch_ground_truth` 的独立副本输出。源 MuJoCo 模型仍只承担镜像运动学/传感器计算，Newton SolverMuJoCo 原生 CPU 后端推进动力学。
- 控制器/任务：`experiments/newton_switch.py` 选择真值或 RGB-D 观测；两者复用同一套定位后目标生成、增量 IK、低刚度 PD 和重力前馈。任务不能直接修改求解器或开关挡位。
- 仿真：`runtime/workbench.py` 调度任务、推进物理、记录日志；`apps/workbench_viewer.py` 显示定位来源，并接受 B/N。没有新增第二套运行框架。

## 执行流程

获取真实开关位姿 → 移动到观察/准备姿态 → 等待 B 开灯或 N 关灯 → 对准上/下按压区 → 其余手指弯曲、食指伸直 → 接近、物理按压、撤手 → 实际挡位确认 → 保持状态、接受下一次指令。

真值模式不请求视觉检测，不需要 RGB-D 渲染。成功仍必须有 PRESS 阶段食指末节或指尖与 rocker 的有力接触，并且撤手后实际挡位正确。只读取位姿与状态，不通过写入挡位完成任务。结果包含 `position_source=sim`、`state_verified=true`；`visual_verified=false`，明确没有视觉验收。

随机面板当前在 8×8 cm 区域采样（2026-11-15 扩大），每次 reset 更新，连续开关时保留现场。完整机器人固定基座；没有新增行走、平衡或物块抓取策略。

## 运行

在 framework 目录执行：

```bash
# 图形：获取真值后按 B/N，连续操作无需重置
PYGLFW_LIBRARY_VARIANT=x11 .venv/bin/python -m experiments.newton_switch
# 无窗口真值测试，完全关闭传感器
.venv/bin/python -m experiments.newton_switch run.headless=true run.render_sensors=false run.realtime=false run.seed=0 run.episodes=3
# 关灯
.venv/bin/python -m experiments.newton_switch task.desired_on=false run.headless=true run.render_sensors=false run.realtime=false run.seed=1 run.episodes=3
# 切回腕部视觉方式
.venv/bin/python -m experiments.newton_switch task.position_source=vision run.headless=true run.render_sensors=true run.realtime=false
```

现有 `experiments.verify_switch` 显式选用 vision，保留目标不可见时不得盲按的独立验收。后续接入 FoundationPose 时应通过独立感知适配输出同类面板位姿，再复用当前任务控制链；不将 ROS 通信写入 IK 或物理环境。

验收：种子 0 三次随机开灯通过（16.72、11.84、22.26 仿真秒）；种子 1 三次随机关灯通过（12.20、12.10、12.08 秒），均关闭传感器且要求食指接触与真实挡位确认。`task.position_source=vision` 的单次回归也通过。连续操作与快照独立性可运行 `.venv/bin/python -m experiments.verify_switch_sim_pose` 验证。

2026-11-15：随机区域中心改为 `[0.64,-0.19,1.26]` m，Y/Z 半范围均为 0.04 m，即 Y ∈ [-0.23,-0.15] m、Z ∈ [1.22,1.30] m。中心相对原位置向机器人右侧和下方各移 1 cm，覆盖原 6×6 cm 区域。真值定位模式下，四个角点各连续开灯、关灯共 8 项通过。10/12 cm 候选区域出现边界失败，未采用为默认。边界成功不代表区域内所有随机位置均已穷举验证。

# 现有 PC4 左手抓银块

本页适用于现有 x86 PC4。新机器人 PC4 若承担原 PC3 的 ARM 运控职责，按[日常启停](DAILY_STARTUP_TMUX.md)中的 PC3 流程配置，核对目标机环境、网卡和 bridge 工作空间。

## 启动

1. 按[日常启停](DAILY_STARTUP_TMUX.md)对时，启动 PC5 硬件、识别及笔记本查看器和框选窗口。现有 PC4 示例地址为 `unitree@192.168.123.164`，PC5 为 `unitree@192.168.123.165`；以现场地址为准。已有 tmux 会话先重连，避免重复启动。
2. 确认右腕 26 号电机 `0x200` 故障已解除，做好现场支撑。默认姿态和站立仍会控制右臂。
3. 在 PC4 登录并创建或重连运控会话：

   ```bash
   ssh unitree@192.168.123.164
   tmux new -s h1_pc4
   ```

4. 在会话中启动运控：

   ```bash
   cd ~/sim/newton_h1_2_scene
   source realworld/env/activate_ros2.sh
   export H1_CONTROL_MODE=grasp
   export H1_OBSERVATION_CAMERA=head
   export H1_TASK_DIR="$PWD/realworld/grasp/tasks/silver_block"
   ros2 launch realworld/deployment/pc4_control.launch.py
   ```

银块任务默认使用左手和头部相机，旧右手示教数据会按[控制逻辑](../grasp/CONTROL.md)镜像。PC4 默认策略为 `23551`、IK 为 `foot_cartesian`；可通过 `policy` 参数覆盖策略。核对日志中的 `Grasp side: left`、`Observation camera: head` 和策略路径。

只重启运控时，若本次上电已对时，PC5 和笔记本窗口均在运行，先停控并退出旧运控进程，再从第 3 步继续。

## 抓取与停机

按[日常遥控和停机步骤](DAILY_STARTUP_TMUX.md#遥控器)接管、启用站立策略、框选和抓取。`X` 或 `B` 请求抓取收尾，停控使用 `L1+Up+A` 或 `L2+Up+Left`；确认 `Stopped robot control.` 后退出进程。出现 `BODY STOP NOT CONFIRMED` 时按现场停机流程处理。

当前任务为 `attempt_only`，运动、手指实测到位及模型几何检查已关闭。`HOLD_UNVERIFIED` 表示抓取结果待验证，现场须确认实际姿态和抓取状态。

## 代码比对与更新

以笔记本当前工作区为准，分别列出本地新增、内容不同和仅目标机存在的文件：

| 机器 | 比对范围 |
| --- | --- |
| 控制机 | 运控、共同抓取代码、任务配置、启动入口、策略 ONNX 和 YAML、`pose_tracker_msgs` |
| PC5 | 识别入口、框选协调器、物体清单和 mesh、`pose_tracker_ros2` 的 `src/` 和 `core/` |

单独核对各机配置、标定和示教数据；只同步需要更新的文件，保留机器专属修改。按差异重建受影响的 ROS 包，复查并记录更新文件。完成同步后再按现场流程验证三机通信与真机抓取。

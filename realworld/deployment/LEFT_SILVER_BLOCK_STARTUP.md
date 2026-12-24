# 左手抓银块｜PC4 + PC5 启停

[银块任务](../grasp/tasks/silver_block/task.yaml)默认用左手和头部相机。PC4 默认使用站立策略 `23551` 和 `foot_cartesian`。直接复用右手示教的预抓取和抓取姿态。

**只重启运控**时，如果本次上电已对时、PC5 硬件和识别都在运行、笔记本两个窗口已打开，先停控并退出旧运控进程，再直接看第 4 步。

**启动前确认右腕 26 号电机的 `0x200` 故障已解除。** 默认姿态和站立仍会控制右臂。做好现场支撑，故障未解除时不要使能。

每个终端都从笔记本打开。SSH 登录成功后再执行下一段。已有 tmux 会话时用 `tmux ls` 查看，用 `tmux attach -t 会话名` 重连，避免重复启动。

## 1｜笔记本对时

每次上电执行，两次均通过后继续。

```bash
cd /home/lnln/sim/newton_h1_2_scene
H1_ROBOT_SSH=unitree@192.168.123.164 bash realworld/connect_robot.sh --sync-only
H1_ROBOT_SSH=unitree@192.168.123.165 bash realworld/connect_robot.sh --sync-only
```

## 2｜PC5 启动头部相机、灵巧手和雷达

```bash
ssh unitree@192.168.123.165
```

进入 PC5 后创建会话。

```bash
tmux new -s h1_pc5_hw
```

在会话中执行，确认驱动启动正常后保留该终端。

```bash
source ~/miniforge3/etc/profile.d/conda.sh
conda activate pose_tracker
ros2 launch ~/sim/newton_h1_2_scene/realworld/deployment/pc5_drivers.launch.py
```

## 3｜PC5 启动 SAM2 和 FoundationPose

另开一个笔记本终端，重新登录 PC5。

```bash
ssh unitree@192.168.123.165
```

确认提示符是 `unitree@unitree-b2-nx5`，再创建会话。

```bash
tmux new -s h1_pc5_vision
```

在会话中执行。默认使用头部相机。

```bash
source ~/miniforge3/etc/profile.d/conda.sh
conda activate pose_tracker
ros2 launch ~/sim/newton_h1_2_scene/realworld/deployment/pc5_foundationpose.launch.py
```

## 4｜PC4 启动 bridge 和运控

```bash
ssh unitree@192.168.123.164
```

进入 PC4 后创建会话。若已在原会话内退出旧进程，直接执行下一段运控命令。

```bash
tmux new -s h1_pc4
```

```bash
cd ~/sim/newton_h1_2_scene
source realworld/env/activate_ros2.sh
export H1_CONTROL_MODE=grasp
export H1_OBSERVATION_CAMERA=head
export H1_TASK_DIR="$PWD/realworld/grasp/tasks/silver_block"
ros2 launch realworld/deployment/pc4_control.launch.py
```

核对日志中的 `Grasp side: left`、`Observation camera: head` 和 `policy_model_23551.onnx`。若侧别或策略不符，先退出检查任务目录和启动参数。

## 5｜笔记本打开两个窗口

在笔记本本地终端启动可视化。

```bash
cd /home/lnln/sim/newton_h1_2_scene
bash realworld/deployment/laptop.sh viewer
```

另开一个本地终端启动框选窗口。

```bash
cd /home/lnln/sim/newton_h1_2_scene
bash realworld/deployment/laptop.sh manual
```

## 6｜遥控抓取和停机

1. 按 `L2 + R2`，等待接管确认。
2. 按 `L2 + START`，等默认姿态过渡结束。
3. 摇杆回中，按 `L1 + R1 + A` 启用站立策略。
4. 按 `X` 开始抓取。首次观察在笔记本拖框选中银块并确认。后续可复用首帧参考，识别重启后重新框选。
5. 按 `X` 或 `B` 请求收尾。**B 不会停控。**
6. 做好支撑，按 `L1 + ↑ + A` 或 `L2 + ↑ + ←` 停控。确认 PC4 显示 `Stopped robot control.`。若显示 `BODY STOP NOT CONFIRMED`，按现场停机流程处理。
7. 依次在 PC4 运控、PC5 识别、PC5 硬件终端按 `Ctrl+C`，等进程退出。按 `Ctrl+B` 再按 `D` 只会离开 tmux，程序仍在运行。

当前为 `attempt_only`，运动和手指实测到位检查、模型几何检查均关闭。`HOLD_UNVERIFIED` 不代表已抓稳。

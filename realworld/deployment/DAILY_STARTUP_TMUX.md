# 真机日常启停

以下用头部相机抓纸盒。首次部署先核对[三机配置](ARCHITECTURE.md)、网络和现场支撑。三机联调和真机抓取尚未验证。

**已有 tmux 会话就重连，避免重复启动。** 按 `Ctrl+b`，松开后按 `d`，程序会继续运行。

直线导航的 PC5 定位、PC3 站立模式和 Laptop 地图选点步骤见[地图与导航](../localization/README.md#直线导航未完成真机验证)；该功能尚未真机验证。

## 终端 1｜Laptop 对时

每次上电执行，两次都通过后再继续。对时以亚秒精度设置，验证时差估计值与测量不确定度之和须不超过 0.25 秒；这不保证后续不会漂移。不要在机器人运动或依赖时间戳的进程运行期间调整系统时钟。

```bash
cd /home/lnln/sim/newton_h1_2_scene

# PC3
H1_ROBOT_SSH=unitree@192.168.123.163 bash realworld/connect_robot.sh --sync-only

# PC5
H1_ROBOT_SSH=unitree@192.168.123.165 bash realworld/connect_robot.sh --sync-only
```

## 终端 2｜PC5 启动传感器和识别

```bash
ssh unitree@192.168.123.165
```

出现 `ros:foxy(1) noetic(2) ?` 时按 Enter。

**① 启动头部相机、Inspire 和 Livox**

如需建图或自动重定位，先看 [PC5 地图流程](../localization/README.md)，在下方硬件启动命令末尾加 `lidar_format:=custom`，再单独启动 `pc5_slam.launch.py`。

```bash
tmux new-session -s h1_pc5_hw
```

进入 tmux 后执行

```bash
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate pose_tracker
ros2 launch /home/unitree/sim/newton_h1_2_scene/realworld/deployment/pc5_drivers.launch.py
```

确认驱动无报错，按 `Ctrl+b` 再按 `d`，回到 PC5 终端。

**② 启动 SAM2 和 FoundationPose**

```bash
tmux new-session -s h1_pc5_vision
```

进入 tmux 后执行

```bash
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate pose_tracker
ros2 launch /home/unitree/sim/newton_h1_2_scene/realworld/deployment/pc5_foundationpose.launch.py camera:=head
```

使用右腕时，另启右腕驱动，将上面的参数改为 `camera:=right`，PC3 也选 `right`。详见[视觉链路](../grasp/PERCEPTION.md)。

## 终端 3｜PC3 启动 bridge 和运控

```bash
ssh unitree@192.168.123.163
```

登录后创建会话

```bash
tmux new-session -s h1_pc3
```

**① 加载环境，选择模式、任务和策略**

```bash
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate h1_control

export H1_CONTROL_MODE=grasp         # grasp 抓取，teach 示教，stand 站立遥控
export H1_DIRECT_NAVIGATION=1        # 可选：stand / grasp 启用地图选点导航；示教不启用
export H1_OBSERVATION_CAMERA=head
unset H1_HEAD_CAMERA_CALIBRATION
export H1_TASK_DIR=/home/unitree/sim/newton_h1_2_scene/realworld/grasp/tasks/silver_block

POLICY_ID=23551                      # 可选 18463、21007、23551
export H1_STANDING_POLICY=/home/unitree/sim/h1_2_policy_${POLICY_ID}_nominal/policy_model_${POLICY_ID}.onnx
```

- 银块用 `silver_block` 替换目录末尾的 `paper_box_head`，按[任务配置](../grasp/tasks/README.md)核对相机。示教和抓取用同一目录，抓取前须完成示教。
- 切换策略只改 `POLICY_ID`，重新执行上面的变量设置。ONNX 旁须有同名 YAML。23551 已通过离线推理，尚未真机验证。

**示教模式**请在启动前将 `H1_CONTROL_MODE` 改为 `teach`，按[示教操作文档](../grasp/TEACHING.md)记录物体、预抓取位和抓取位。

**② 启动并核对日志中的 `Policy:`**

```bash
ros2 launch /home/unitree/sim/newton_h1_2_scene/realworld/deployment/pc3.launch.py policy:="$H1_STANDING_POLICY"
```

启动后需用遥控器使能。切换模式、任务或策略前，先停控并退出旧进程。

抓取模式下先导航到桌前时，地图页显示 `result: reached` 只代表定位判断到点；现场确认机器人实际停稳、桌面和目标位置后，再按 `X` 启动现有抓取流程。导航中按 `X` 或 `B` 只取消导航；待停稳后需另按 `X`。抓取仍为 `attempt_only`，并非已验证实测抓稳。

## 终端 4｜Laptop 可视化

```bash
cd /home/lnln/sim/newton_h1_2_scene
bash realworld/deployment/laptop.sh viewer
```

## 终端 5｜Laptop 框选

```bash
cd /home/lnln/sim/newton_h1_2_scene
bash realworld/deployment/laptop.sh manual
```

首次观察拖框并确认，后续自动复用首帧参考。每轮检查识别结果，选错可重画。识别进程重启后重新框选。

## 遥控器

| 操作 | 按键 |
| --- | --- |
| 接管 | `L2+R2`，等待终端确认 |
| 进入默认姿态 | `L2+START` |
| 启用站立策略 | 默认位过渡结束后按 `L1+R1+A` |
| 行走 | 摇杆回中，按 `A` 开关 |
| 抓取 | `X` 开始或请求收尾，`B` 复位行走并请求收尾 |
| 示教 | `X` 重新观察，`B` 保持，按住 `L2+Y` 柔顺示教，松开后按[示教步骤](../grasp/TEACHING.md)保存 |
| 停控 | `L1+Up+A` 或 `L2+Up+Left` |

当前为 `attempt_only`，已关闭运动、手指实测到位及模型几何检查。`HOLD_UNVERIFIED` 不代表抓稳，命令完成不代表实测到位。详见[控制说明](../grasp/CONTROL.md)。

## 查看和重连

登录对应电脑后运行 `tmux ls`，按需执行其中一条。

```bash
# PC3 运控
tmux attach-session -t h1_pc3

# PC5 识别
tmux attach-session -t h1_pc5_vision

# PC5 硬件
tmux attach-session -t h1_pc5_hw
```

## 停控和关机

1. 按现场规程做好支撑。抓取中可按 `B` 等待收尾，**B 不会停控**。
2. 按 `L1+Up+A` 或 `L2+Up+Left`，确认 PC3 显示 `Stopped robot control.`。若显示 `BODY STOP NOT CONFIRMED`，按现场停机流程处理。
3. 依次进入 PC3 运控、PC5 识别、PC5 硬件会话，分别按 `Ctrl+C`，等进程退出后再关机。断开 SSH 不会停控。

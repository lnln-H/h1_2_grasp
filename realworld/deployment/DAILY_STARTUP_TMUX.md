# PC3、PC5 与 Laptop 启动和停止

本文是当前日常操作入口。代码已完成离线初始化和部分测试，**尚未完成新架构的三机联调和真机抓取验证**；第一次部署须先核对各机文件、环境、模型、网络与现场设备，并根据现场规程安排支撑和停控。架构和各模块入口见 [系统架构](ARCHITECTURE.md)。

2026-12-13 已将本次重构的 PC3 运控、任务目录及 PC5 分离入口、识别清单和硬件环境适配脚本同步到两机；PC3 两个任务通过离线检查，PC5 launch 参数和硬件依赖检查通过。同步不代表设备实流或三机联调通过，后续变更也需要重新同步。

## 0. 启动前核对

| 设备 | 当前职责 | 例子 |
| --- | --- | --- |
| PC3 | 原 bridge、站立/遥控、示教或抓取 | `unitree@192.168.123.163` |
| PC5 | 右腕及头部相机、Inspire、Livox、SAM2 和 FoundationPose | `unitree@192.168.123.165` |
| Laptop | 对时、人工框选、可选可视化 | `/home/lnln/sim` |

三个设备需配置同一 ROS domain（当前 0）、CycloneDDS 网络和可互通网卡；PC3/PC5 配置默认 `eth10`，Laptop 网卡按 `site.env` 实际填写。相机序列号和手部串口以 PC5 的 `/home/unitree/h1_deployment/site.env` 为准。

确认各机部署的是匹配版本：PC3 的 `realworld/grasp/`、`realworld/env/`、`realworld/deployment/`、共同 `src/h1_2_wbc/` 及所选任务/策略；PC5 的分离 launch、配置、tracker 已安装工作空间及 `pc5_tracker.yaml` 中**所有** mesh；Laptop 的 `laptop.sh`、`manual_box_window.py` 和 tracker 消息/图像依赖。同步时保留 PC3 上需要的示教数据，不用旧文件覆盖现场新采集的任务。用户提供的路径是设备示例，实际不同时修改各机配置。

PC3 的 `config/pc3.yaml` 选择外部 bridge 工作空间和环境；PC5 的 `config/pc5.yaml` 选择驱动、tracker、环境和网卡。外部 bridge 必须已构建，其参数文件与运行的 bridge 一致。机器人控制进程只能有一套；不要在 Laptop 同时启动 bridge、tracker 或运控。

## 1. 每次上电先对时

在 Laptop 本机交互终端执行，按提示输入所需密码：

```bash
H1_ROBOT_SSH=unitree@192.168.123.163 bash /home/lnln/sim/newton_h1_2_scene/realworld/connect_robot.sh --sync-only
H1_ROBOT_SSH=unitree@192.168.123.165 bash /home/lnln/sim/newton_h1_2_scene/realworld/connect_robot.sh --sync-only
```

两次均显示通过后继续。这是一次性对时，重启后需重新执行；出现时钟问题时先停止相关程序再重新对时。

## 2. PC5：分别启动硬件和识别

SSH 到 PC5，进入硬件会话：

```bash
ssh unitree@192.168.123.165
tmux new-session -s h1_pc5_hw
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate pose_tracker
ros2 launch /home/unitree/sim/newton_h1_2_scene/realworld/deployment/pc5_drivers.launch.py 
```

硬件入口启动右腕和头部相机、Inspire 手与 Livox；默认不启左腕，`enable_lidar:=false` 可关闭雷达。确认相机、串口和驱动没有报错，按 `Ctrl+b`、松开后按 `d` 脱离会话。

在 PC5 新建另一个会话启动识别：

```bash
tmux new-session -s h1_pc5_vision
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate pose_tracker
ros2 launch /home/unitree/sim/newton_h1_2_scene/realworld/deployment/pc5_foundationpose.launch.py camera:=head
```

识别入口在 PC5 启动 SAM2 和 FoundationPose，默认 `torch`。脱离会话让程序继续运行。

使用头部相机时，上面的 PC5 识别命令末尾加 `camera:=head`，硬件入口不变。PC3 启动命令前额外设置 `export H1_OBSERVATION_CAMERA=head`；若先前设置过外参覆盖，还需执行 `unset H1_HEAD_CAMERA_CALIBRATION`。

## 3. PC3：选择一种运控模式

SSH 到 PC3 并创建会话：

```bash
ssh unitree@192.168.123.163
tmux new-session -s h1_pc3
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate h1_control
export H1_CONTROL_MODE=teach
export H1_OBSERVATION_CAMERA=head
unset H1_HEAD_CAMERA_CALIBRATION
export H1_TASK_DIR=/home/unitree/sim/newton_h1_2_scene/realworld/grasp/tasks/paper_box_head
export H1_STANDING_POLICY=/home/unitree/sim/h1_2_policy_18463_nominal/policy_model_18463.onnx

ros2 launch /home/unitree/sim/newton_h1_2_scene/realworld/deployment/pc3.launch.py policy:="$H1_STANDING_POLICY"
```

`H1_CONTROL_MODE` 只能为 `stand`、`teach`、`grasp`；默认 `grasp`。默认任务为纸盒，银块示例目录是 `/home/unitree/sim/newton_h1_2_scene/realworld/grasp/tasks/silver_block`。也可以将任务目录作为 `task_dir:=绝对路径` 传给 launch。抓取前须有匹配且完整的示教覆盖；任务数据格式见 [任务目录](../grasp/tasks/README.md)。

可选其他站立策略：在 `ros2 launch ...` 后附加 `policy:=/绝对路径/policy_model_<编号>.onnx`，同目录需有同名 YAML。策略、模式和任务在启动时读取；切换前停控、退出旧进程再重启。launch 会启动外部 bridge 和控制程序，但**不自动使能控制或站立策略**。

PC3 上已上传 18463 和 21007 的 ONNX 及同名 YAML，上传后四个文件的 SHA256 与 Laptop 本地副本一致。可在上述 PC3 环境中选择其中一个路径，然后启动：

```bash
export H1_STANDING_POLICY=/home/unitree/sim/h1_2_policy_18463_nominal/policy_model_18463.onnx
# 如需使用 21007，将上一行替换为：
# export H1_STANDING_POLICY=/home/unitree/sim/h1_2_policy_21007_nominal/policy_model_21007.onnx

ros2 launch /home/unitree/sim/newton_h1_2_scene/realworld/deployment/pc3.launch.py \
  policy:="$H1_STANDING_POLICY"
```

`H1_STANDING_POLICY` 是此处使用的 shell 变量，必须通过 `policy:=` 传给 launch；启动日志的 `Policy: ... (config: ...)` 显示实际加载的文件。上传和哈希校验不代表这两套策略已完成 PC3 离线推理或真机验证。

## 4. Laptop：分别启动可视化和框选

在 Laptop 图形桌面打开两个终端，分别执行以下命令。

**终端一：启动只读可视化**

```bash
bash /home/lnln/sim/newton_h1_2_scene/realworld/deployment/laptop.sh viewer
```

服务端历史缓存默认为 64 MiB，静态模型及进程和浏览器其他内存不计入该缓存上限。

**终端二：启动框选窗口**

```bash
bash /home/lnln/sim/newton_h1_2_scene/realworld/deployment/laptop.sh manual
```

窗口跟随 PC5 的请求状态选择相机；首次观察在图像上拖框并确认，框直接发给 PC5。PC5 保存同一物体和相机最近一次成功的像素框，下次在同尺寸新图像自动尝试复用；新框成功后覆盖。复用像素框不能跟踪相机或物体的移动，须检查识别结果，必要时重新框选。PC3、PC5 和 Laptop 必须使用匹配的新版本。新协调流程每轮重新注册并提示，不使用旧 `foundationpose_observe_mode` 区分。

## 5. 遥控、抓取和示教

| 操作 | 按键与行为 |
| --- | --- |
| 接管条件 | `L2+R2`，等待现场终端确认 |
| 启动控制 | `L2+START`，bridge 过渡到默认姿态；策略尚未开启 |
| 启用站立策略 | 默认位过渡结束后按 `L1+R1+A`，进入 STILL |
| 行走 | `A` 开关；开启前先回中摇杆 |
| 抓取模式 | `X` 开始/请求结束抓取；`B` 复位行走并请求收尾 |
| 示教模式 | `X` 重新观察；`B` 保持；按住 `L2+Y` 柔顺示教，松开后保存 |
| 停止机器人控制 | `L1+Up+A`，或 `L2+Up+Left` |

示教操作与保存服务见 [示教文档](../grasp/TEACHING.md)。第二个终端先按该文档配置 PC3 ROS、bridge 和网络环境；确认视觉位姿可信后，依次记录物体和两个姿态，运行中的示教进程决定目标任务：

```bash
bash /home/unitree/sim/newton_h1_2_scene/realworld/grasp/run.sh --pose-debug --save-object
bash /home/unitree/sim/newton_h1_2_scene/realworld/grasp/run.sh --pose-debug --save-pregrasp
bash /home/unitree/sim/newton_h1_2_scene/realworld/grasp/run.sh --pose-debug --save-grasp
```

当前抓取为 `attempt_only`，`HOLD_UNVERIFIED` 不表示已证实抓稳。配置关闭了运动/手指实测到位及模型几何检查；命令完成也不证明实测到位。具体状态、保留检查和当前参数见 [控制](../grasp/CONTROL.md) 与 [共同任务](../../src/h1_2_wbc/tasks/grasp/README.md)。

## 6. 停止、重连和日志

1. 依现场规程让机器人处于可停止站立输出的状态；可按 `B` 请求抓取收尾并等待，`B` 不是停控键。
2. 按 `L1+Up+A`（或 `L2+Up+Left`）停控，查看 PC3 日志确认 `Stopped robot control.`。如提示 `BODY STOP NOT CONFIRMED`，按现场停机流程处理。
3. 进入 PC3 会话，`Ctrl+C` 退出 launch 并等待返回 shell。
4. 分别进入 PC5 的识别和硬件会话，各按 `Ctrl+C`，等待两套进程退出；之后再按正常方式关机。

`tmux attach-session -t h1_pc3`、`-t h1_pc5_hw` 或 `-t h1_pc5_vision` 可重连；`tmux ls` 检查已有会话，避免重复启动。`Ctrl+b` 再按 `d` 只脱离会话，进程继续运行；关闭 SSH 也不等于停控。tmux 不提供开机自启、断电续跑或自动重启。

### 当前 IK 部署说明

PC3 默认 IK 方法为 `foot_cartesian`，会作用于使用该默认 launch 配置的任务；头部纸盒任务的 `rotation_only` 候选选择不预解端点 IK。新方法尚未完成真机验证，当前 `attempt_only` 和关闭实测到位检查的配置不证明阶段结束时机器人已到位。若切回旧 `solve_then_interpolate`，头部纸盒任务还需将 `task.grasp_selection_mode` 改为 `ik_preflight`。

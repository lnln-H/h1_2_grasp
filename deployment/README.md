# 真机使用手册

启动顺序：**bridge → PC5 相机及已有手部驱动 → FoundationPose → 抓取程序 → 遥控器使能 → 观察位停稳后框选物体**。

本文件是日常启动与遥控操作的唯一入口；内部接口和流程见 [抓取实现说明](grasp/README.md)。

以下针对当前纸盒配置 `deployment/grasp/config.yaml`，控制电脑为
`lnln`，PC5 为 `unitree@192.168.123.165`。控制电脑网卡使用现有配置
`enp8s0`，PC5 相机脚本默认使用 `eth10`；实际网卡不同时先替换对应值。
所有进程统一 `ROS_DOMAIN_ID=0`、`ROS_LOCALHOST_ONLY=0` 和 CycloneDDS。
控制程序与 FoundationPose 使用各自的 Pixi 环境，分别打开新终端。

Inspire 驱动须另行保持运行，发布 `/inspire/state` 并订阅 `/inspire/cmd`。
当前项目没有该驱动的启动脚本，不能假定 bridge 或抓取程序会代启它。

## 终端 A：控制电脑，启动 bridge

```bash
cd /home/lnln/sim/newton_h1_2_scene
source deployment/bridge/activate_ros2.sh
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export UNITREE_NETWORK_INTERFACE=enp8s0
source deployment/bridge/setup_unitree.sh

ros2 run robot_bridge H1_2_bridge --ros-args \
  --params-file /home/lnln/sim/sairol_ws/src/humanoid_bridge/robot_bridge/params/H1_2_config.yaml
```

保持该终端运行。根据现场流程用 `L2 + R2` 切换 debug 模式，确保
`/lowcmd` 只有 `robot_bridge` 一个发布者。不要同时运行其他身体控制器。

`setup_unitree.sh` 优先加载本项目 `outputs/bridge_ws/install`；没有该构建时
加载已有的 `sairol_ws/install`。读取原始参数文件不会修改 `sairol_ws`。
若需要重新构建 CRC 修复，先停止控制和 bridge，再执行
`bash deployment/bridge/build.sh`；源码副本和编译输出均在本项目中。

## 终端 B：登录 PC5，启动相机

在控制电脑的新终端登录 PC5：

```bash
ssh unitree@192.168.123.165
```

进入 PC5 后运行已有部署副本：

```bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export REALSENSE_DDS_INTERFACE=eth10
bash /home/unitree/scripts/start_three_realsense.sh --right
```

真机抓取使用右腕相机，`--right` 只启动右相机；需要全部三台时去掉
`--right`。脚本会加载 PC5 的 `ros2_humble` Conda 环境和 CycloneDDS。
保持该 SSH 终端运行。

本地维护源文件位于 `deployment/cameras/`。PC5 尚无副本或需要更新时，
可在启动相机前从控制电脑执行以下部署命令；已运行的节点不会自动加载更新：

```bash
ssh unitree@192.168.123.165 'mkdir -p /home/unitree/scripts'
scp /home/lnln/sim/newton_h1_2_scene/deployment/cameras/start_three_realsense.sh \
    /home/lnln/sim/newton_h1_2_scene/deployment/cameras/three_realsense.launch.py \
    unitree@192.168.123.165:/home/unitree/scripts/
```

PC5 与控制电脑须保持时间同步。已有 chrony 对时正常时无需手动改时；
确需一次性同步时，在相机和控制进程启动前，在控制电脑交互终端运行：

```bash
bash /home/lnln/sim/newton_h1_2_scene/deployment/connect_pc5.sh --sync-only
```

## 终端 C：控制电脑，启动 FoundationPose

使用有图形桌面的新终端，保留手动框选窗口：

```bash
cd /home/lnln/pose_tracker_ros2
eval "$(/home/lnln/.pixi/bin/pixi shell-hook --manifest-path /home/lnln/pose_tracker_ros2/pixi.toml --shell bash --locked)"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export UNITREE_NETWORK_INTERFACE=enp8s0
source /home/lnln/sim/newton_h1_2_scene/deployment/bridge/setup_unitree.sh
source /home/lnln/pose_tracker_ros2/install/local_setup.bash

ros2 launch pose_tracker_bringup tracker.launch.py \
  image:=/camera/right/color/image_raw \
  depth:=/camera/right/aligned_depth_to_color/image_raw \
  camera_info:=/camera/right/color/camera_info \
  manual_prompt:=true \
  manual_object_id:=block \
  manual_mesh_path:=/home/lnln/sim/newton_h1_2_scene/assets/foundationpose/paperbox_85x140x105.obj
```

等待 segmenter 和 tracker 完成模型加载，确认框选窗口有右腕实时图像。
先保留窗口，不必立即确认框选；等终端 D 的右臂进入 `OBSERVE` 并停稳，
再框住纸盒并点击“确认框选”。按 `R` 可重新选择。

RGB、对齐深度和 CameraInfo 必须对应同一右腕相机。当前物体 ID 为
`block`，纸盒尺寸为 `[0.085, 0.140, 0.105]` m，真机自动框选配置已关闭。

## 终端 D：控制电脑，启动抓取程序

```bash
cd /home/lnln/sim/newton_h1_2_scene
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export UNITREE_NETWORK_INTERFACE=enp8s0

# 离线自检，不初始化 ROS、不发送命令；通过后继续。
bash deployment/grasp/run.sh --check

# 只读预检，检查身体反馈、遥控、服务和命令所有权。
bash deployment/grasp/run.sh --preflight

# 启动完整抓取程序，等待遥控器手动使能。
bash deployment/grasp/run.sh --execute
```

逐条执行，前一步报错时先处理该错误。`run.sh` 自动加载项目控制环境、
bridge 环境和 `pose_tracker_msgs`，不需要在这个终端激活 FoundationPose 环境。
`--preflight` 不保证手部及物体识别已就绪；这些条件在按 X 开始抓取时还会检查。

不要同时再运行 `--execute --stand-only`，也不要启动第二个抓取控制器。
`--stand-only` 是禁用抓取的独立模式，不是完整抓取所必需的前置步骤。

## 遥控器操作顺序

| 顺序 | 操作 | 预期结果 |
| --- | --- | --- |
| 1 | 根据现场流程 `L2 + R2`，确认 debug 和命令所有权 | 允许等待本方接管。 |
| 2 | `L2 + START` | 请求默认姿态，打印 `Starting control...`。 |
| 3 | 等待实际默认姿态，人工确认双脚落地承重稳定 | 进入 `WAIT_POLICY`；不会自动启用策略。 |
| 4 | `L1 + R1 + A` | 启用 STILL，打印 `Initialized H1_2 deploy in STILL mode.`。 |
| 5 | 松开上述组合键，单按 `X` | 张手、准备右臂、移动到观察位，随后 `OBSERVE` 等待可信位姿。 |
| 6 | 观察位停稳后，在终端 C 的窗口框选纸盒并确认 | 获取可信测量后自动进行候选选择、预抓取、下降、闭手、抬升及保持。 |

本控制器不检测双脚是否实际承重；默认姿态计时结束不能代替人工确认。
框选确认后，`OBSERVE` 收到可信位姿便会继续动作，不会再弹一次运动确认。
拖框和确认时保持相机、机器人和物体静止。

## 终端 E：可选，只读排查

```bash
source /home/lnln/sim/newton_h1_2_scene/deployment/bridge/activate_ros2.sh
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export UNITREE_NETWORK_INTERFACE=enp8s0
source /home/lnln/sim/newton_h1_2_scene/deployment/bridge/setup_unitree.sh
source /home/lnln/pose_tracker_ros2/install/local_setup.bash

ros2 topic info /lowcmd --verbose --no-daemon
ros2 topic info /inspire/state --verbose --no-daemon
ros2 topic info /inspire/cmd --verbose --no-daemon
ros2 topic echo /pose_tracker/object_poses --once
```

相机频率可单独用 `ros2 topic hz /camera/right/color/image_raw` 和
`ros2 topic hz /camera/right/aligned_depth_to_color/image_raw` 查看；按 Ctrl+C
结束频率检查。仅有话题名不能证明相机正在出帧。

## 取消与退出

- 再按 `X` 或按 `B`：取消抓取并回默认腰臂目标；B 还关闭行走，不会自动松手。
- `L1 + 上 + A` 或 `L2 + 上 + 左`：请求停止身体控制。
- 结束运行时，按现场流程先处理身体支撑和手中物体，再结束抓取程序，
  随后关闭 FoundationPose、相机和 bridge。抓取程序 Ctrl+C 会尝试停止身体控制。

停止控制可能撤掉支撑，不等于阻尼或硬件急停，也不会停止灵巧手。
当前真机流程尚未验证完整避碰和抓牢判定，抬升结束不代表已经抓牢。

## 遥控器完整功能

| 步骤 / 按键 | 行为 | policy 是否运行 |
| --- | --- | --- |
| 启动 bridge 和本程序 | 读取身体/遥控数据，进入 `WAIT_START`，无客户端运动命令 | 否 |
| `L2 + START` | 请求 `/start_control`，由 bridge 过渡到模型绑定的全身默认姿态 | 否 |
| 默认过渡计时结束（与参考一致） | 进入 `WAIT_POLICY`，无限期等待第二次使能；不自动进入策略，也不把计时结束当作姿态达成证明 | 否 |
| 操作者确认双脚落地并承重稳定后，`L1 + R1 + A` | 清空策略历史与上一动作，启用零速度 STILL 模式 | 是 |
| 单按 `A` | 切换摇杆行走使能；启用后必须先回中 | 是 |
| 单按 `X` | 将参考脚本的 reaching 开关接为在线抓取任务开关 | 是 |
| 持续按住 `L2 + Y` 超过 0.5 秒 | 进入双臂示教：双臂 Kp=0，保留原 Kd 和模型重力前馈；腰和腿控制不变 | 是 |
| 松开 `L2 + Y` | 在收到新鲜身体反馈时，将双臂目标设为实测关节角并恢复原 PD | 是 |
| 再按 `X`，或按 `B` | 停止抓取目标跟踪，腰臂限速回默认；`B` 还会关闭行走 | 是 |
| `L1 + Up + A` 或 `L2 + Up + Left` | 请求停止身体控制，关闭 policy/行走/抓取，回到 `WAIT_START` | 否 |
| `Ctrl+C` / SIGTERM | 若本程序曾使能且尚未停止，尝试停止身体控制后退出 | 否 |

**默认姿态完成不代表双脚落地。** 程序没有足底接触判定，不能替操作者确认承重；第二组按键是独立的人工 policy 使能，悬空时不要按它。不能把时间到了或关节角收敛当作允许进入站立策略。

遥控器读取模型配置中的 `/lf/lowstate` 的 `wireless_remote[40]`，身体反馈仍读高频 `/lowstate`。没有自动回退到另一个遥控源。按键使用参考协议的准确组合，A/X 必须产生新按下沿；松开 policy 使能组合中的 L1/R1、仍按住 A 时，不会误启用行走。

示教仅在策略已接管且阶段为 STAND、没有运行抓取、身体反馈新鲜时可进入，也可在手眼标定模式下使用。先按住 L2，再按住 Y 持续超过 0.5 秒，避免单按 Y 切换标定模式。进入后行走关闭，当前右臂标定点目标被清除；轻扶双臂进行示教，松开任一键后用新鲜实测双臂关节角恢复 PD 并保持。腰关节和下半身仍按原控制运行，手指不受此模式控制。示教不会自动保存点位或采集图片。

控制器在遥控消息超过 0.5 秒未更新时按松键处理；若身体反馈超过 0.25 秒未更新，则保持双臂 Kp=0 并停止使用过期状态计算的双臂重力前馈，等待新鲜反馈后才恢复 PD。若反馈完全无效，原有身体控制故障处理仍可能停止控制；停控可能撤掉身体支撑。示教使用的重力补偿取决于模型和 IMU，未包含实物相机、支架与线缆的准确质量，手臂可能下沉。此功能仅完成离线验证，尚未真机验证。

摇杆逻辑与参考脚本一致：`ly` 前后、`-lx` 横移，平移合速度上限 0.3 m/s；`-rx` 控制 yaw，上限来自模型绑定配置，当前为 0.3 rad/s。中心 5% 归零。超过 0.5 秒未收到新遥控包时速度归零，恢复后需要重新回中；不是 0.5 秒没有拨动摇杆就停止。抓取现场建议保持 STILL，不使用摇杆移动。

## 代码位置

| 目录或文件 | 职责 |
| --- | --- |
| `deployment/grasp/real_grasp.py`、`run.sh` | 抓取主程序与启动脚本。 |
| `deployment/grasp/config.yaml` | 当前真机参数、观察位姿、手眼标定和手指目标。 |
| `deployment/calibration/` | 只读采集图像、相机内参和反馈 FK/TF。 |
| `deployment/cameras/` | PC5 相机脚本的维护源文件。 |
| `deployment/bridge/` | 环境和独立构建脚本；构建说明见 [bridge 构建](bridge/README.md)。 |
| `visualization/` | 独立只读查看器，见 [查看器手册](../visualization/README.md)。 |
| `scripts/test_pelvis_ik.py` | 固定 Pelvis 的离线 IK 求解与误差绘图。 |

标定步骤统一见 [手眼标定手册](../docs/hand_eye.md)。

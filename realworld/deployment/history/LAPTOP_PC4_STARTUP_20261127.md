> 历史方案：控制电脑运控与识别、PC4 相机和手部驱动。下文保留当时的操作与配置说明，不作为当前启动入口。当前采用 PC3 运控 / PC5 传感器与识别，见[日常启停](../DAILY_STARTUP_TMUX.md)。

# 真机运行

当前机器人 PC4（`unitree@192.168.123.164`）相机与手部驱动已部署，路径及验收结果见[PC4 部署说明](../PC4_INSTALL_20261127.md)。原 ARM PC5 离线部署见[部署包与脚本说明](../README.md)。

当前站立策略为 `h1_2_policy_15919_nominal`（`model_15919.pt` 导出）；仿真和真机共同使用项目内 `src/h1_2_wbc/assets/standing/policy_model_15919.onnx`，真机绑定配置为同目录 `policy_model_15919.yaml`。输入339维、输出12腿关节、50 Hz，启动命令不变。

真机抓取位姿偏移、准备/闭合手型、时长、IK容差和执行参数统一在 [realworld/grasp/tuning.yaml](../../grasp/tuning.yaml) 修改，详见[真机抓取调参](../../../docs/grasp_tuning.md)。仅真机加载，修改不会影响仿真；`realworld/grasp/config.yaml` 保留硬件、标定、话题、基础 profile 和微调文件路径。修改后重启抓取程序，启动顺序和命令不变。

顺序：**bridge → PC4 相机和 Inspire 驱动 → FoundationPose → 抓取程序 → 遥控器使能**。
当前控制电脑网卡 `enxec1ac310d01d`，PC4 `eth0`，统一 domain 0、CycloneDDS。仿真另用 domain 25。
PC4 Inspire 沿用原入口 `/home/unitree/dfx_inspire_service/build/inspire_h1`，提供 `/inspire/state`、`/inspire/cmd`；抓取程序不代启该驱动。

当前视觉转换输出和共同 IK 求解均以骨盆为基准。抓取日志 `calibrated RGB-D object pose` 标记 `frame=pelvis`，其中 Z 是相对骨盆的高度，不是离地高度。FoundationPose 原始 ROS 话题仍保持相机光学坐标；`task_ground` 只用于场景与地面表示。启动命令不变，重启抓取程序后加载修改。

## 终端 A：bridge（控制电脑）

```bash
cd /home/lnln/sim/newton_h1_2_scene
source realworld/env/activate_ros2.sh
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export UNITREE_NETWORK_INTERFACE=enxec1ac310d01d
source realworld/env/setup_unitree.sh
ros2 run robot_bridge H1_2_bridge --ros-args \
  --params-file /home/lnln/sim/sairol_ws/src/humanoid_bridge/robot_bridge/params/H1_2_config.yaml
```

保持终端运行，不要同时运行第二个身体控制器。

## 终端 B：右腕相机（登录 PC4 后执行）

先 `ssh unitree@192.168.123.164`，登录后执行：

```bash
bash /home/unitree/scripts/start_three_realsense.sh --right
```

去掉 `--right` 启动已配置的右腕与头部两台相机；当前没有配置左腕。脚本自行加载 PC4 的系统 Humble 和相机工作空间，无需 Conda。

另开 PC4 终端启动手驱动：

```bash
cd /home/unitree/dfx_inspire_service/build
env -u LD_LIBRARY_PATH -u CYCLONEDDS_URI ./inspire_h1 -s /dev/ttyUSB0 --network eth0
```

连接并对时：移动机器人 PC4 使用 `bash realworld/connect_pc4_yidong.sh`，默认目标为 `unitree@192.168.123.164`，可通过 `H1_PC4_YIDONG_SSH` 覆盖；当前有线连接机器人的 PC5 使用 `bash realworld/connect_pc5.sh`，默认目标为 `unitree@192.168.123.165`，可通过 `H1_PC5_SSH` 覆盖。两份脚本均先对时再进入 SSH，只对时可加 `--sync-only`，定时对时可用 `--watch [间隔秒数]`（默认 300 秒，至少 10 秒）。请在抓取和相机停止后对时，随后启动相机。

## 终端 C：FoundationPose（控制电脑）

```bash
cd /home/lnln/pose_tracker_ros2
eval "$(/home/lnln/.pixi/bin/pixi shell-hook --manifest-path /home/lnln/pose_tracker_ros2/pixi.toml --shell bash --locked)"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export UNITREE_NETWORK_INTERFACE=enxec1ac310d01d
source /home/lnln/sim/newton_h1_2_scene/realworld/env/setup_unitree.sh
source install/local_setup.bash
ros2 launch pose_tracker_bringup tracker.launch.py \
  image:=/camera/right/color/image_raw \
  depth:=/camera/right/aligned_depth_to_color/image_raw \
  camera_info:=/camera/right/color/camera_info \
  manual_prompt:=false
```

等待模型加载完成。当前自动框选已启用，观察位停稳后由抓取程序注册网格、提交 SAM2 框；无需人工拖框。视野内保留单个纸盒，识别期间保持静止。

## 终端 D：抓取程序（控制电脑）

`cartesian_interpolate` 为任务空间插补；改为 `solve_then_interpolate` 使用关节空间。只在启动时选择。

```bash
cd /home/lnln/sim/newton_h1_2_scene
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export UNITREE_NETWORK_INTERFACE=enxec1ac310d01d
bash realworld/grasp/run.sh --execute --ik-method cartesian_interpolate
```

程序加载环境后等待人工使能，不会自动站立或抓取。不要并行运行 `--stand-only` 或另一个控制器。

## 遥控器

| 顺序/按键 | 操作 |
| --- | --- |
| 1. `L2 + R2` | 按现场流程进入 debug；`/lowcmd` 由 bridge 独占发布 |
| 2. `L2 + START` | 请求默认姿态 |
| 3. 人工确认双脚落地承重稳定 | 默认姿态计时结束不代表已经站稳 |
| 4. `L1 + R1 + A` | 启用 STILL；松开组合键后再按下一键 |
| 5. 单按 `X` | 观察、自动识别、选姿、抓取和抬升 |
| 再按 `X` / `B` | 取消并限速回默认腰臂目标；不自动松手，B 另关闭行走 |
| 单按 `A` | 切换摇杆行走；抓取时保持 STILL |
| 单按 `上 / 下 / 左 / 右` | 行走已使能、摇杆已回中后，前 / 后 / 左 / 右速度每次增量 0.05 m/s；松开后保持，长按不重复累加；平移合速度最高 0.3 m/s |
| `F1` | 行走速度（含转向）清零；方向键可重新加速，`A` 关闭再开启行走可恢复摇杆控制 |
| `L2 + Y` 持续超过 0.5 秒 | STAND/标定模式下双臂示教；Kp=0，保留阻尼与模型重力前馈；松键后按新鲜实测角恢复 PD |
| `L1 + 上 + A` / `L2 + 上 + 左` | 请求停止身体控制 |

方向键调速期间不叠加摇杆输入；反向键按每次 0.05 m/s 抵消原方向速度。标定模式中上下仍为前后选点，左右不调速。关闭行走、重新使能策略、抓取或遥控数据超时（0.5 秒）会清除方向键速度；恢复后需摇杆回中并重新按键。

停止可能撤掉身体支撑，不是阻尼或硬件急停，也不停止灵巧手。退出前先处理支撑和手中物体，再关闭抓取程序、识别器、相机、bridge。
示教时托护双臂。

[标定启动](../../../docs/hand_eye.md) · [查看器启动](../../visualization/README.md) · [环境加载](../../env/README.md)

当前真机测试已关闭 MuJoCo 碰撞、路径/手指接触限制及物块重规划；启动日志打印从真机微调文件加载的 `geometry_checks`、`object_replanning`、`allow_waist` 实际值。

当前 `motion_feedback_checks_enabled=false`：实测位置、姿态、关节误差和速度不再作为阶段推进条件；按指令插值完成及原有阶段计时推进。`interface_checks_enabled=false`：客户端不以驱动服务是否已就绪、发布者/订阅者数量或 `/lowcmd` 所有权阻断启动和执行，启动仍实际调用 bridge 服务；服务失败不伪装为启动成功。`runtime_error_policy=hold_last`：运行期数据/程序异常跳过该周期，保留上次有效身体与手部目标并节流告警，后续周期重试；不因此进入 FAULT_HOLD 或退出。没有首个有效身体状态时仍无法初始化控制。IK/视觉明确报告的任务失败及人工停止保持原有处理，关节限位和指令限速保留，无效数值不下发。bridge 本体及其内部机制不改动。

共享纸盒 profile 的实际位置标准已与预抓取 IK 统一为 3 cm；真机当前关闭实测到位判断，该数值仍用于显示误差标准和启用到位检查的仿真模式。

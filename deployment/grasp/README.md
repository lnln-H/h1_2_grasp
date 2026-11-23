# 真机抓取实现与参数

启动、相机、FoundationPose 和遥控操作统一见 [真机使用手册](../README.md)。
本文只说明控制接口、坐标约定、候选选择和运行限制。
交接实现的来源与 SHA256 保存在 [REFERENCE.json](REFERENCE.json)。

## 停止不等于阻尼

参考交接脚本调用 `/stop_control`，没有主动发送阻尼目标。本机 H1-2 bridge 的停止回调只清除 `controlStarted_`，`finishControl_()` 只输出日志。因此本实现也**没有声称停止后进入阻尼**，更没有私自改变参考的停止行为。

停止控制可能撤掉身体支撑，不停止 Inspire 双手，也不等于硬件急停。主动阻尼需要在 bridge 中另行实现并验证，不属于本次参考启动流程改造。程序退出时停止请求若失败，会打印 `BODY STOP NOT CONFIRMED`。

## 全身启动和命令接口

| 接口 | 用途 |
| --- | --- |
| `H1_2WholeBodyController(node, control_frequency=50)` | 创建身体/双手接口，本身不使能；保留客户端自动遥控处理关闭，所有按键由本脚本单一解析，避免重复启动请求 |
| `/start_control`，`bridge_interface/srv/SetDefaultPosition` | 只在收到新的 L2+START 后调用，传入绑定 YAML 的 27 维默认角 |
| `/robot_cmd`，`bridge_interface/msg/RobotCmd` | 只在第二组按键使能 policy 后发布完整 27 关节目标 |
| `/lowstate`，`unitree_hg/msg/LowState` | 身体、关节、torso IMU 反馈 |
| `/lf/lowstate`，同上 | 参考配置指定的遥控数据源；不从这里取关节/IMU |
| `controller.send_hand_cmd(left=..., right=...)` | X 启动抓取后向 `/inspire/cmd` 发布；消息内先右后左，各 6 通道 |
| `/inspire/state`，`unitree_go/msg/MotorStates` | 手部反馈和串口读取失败累计值 `lost` |
| `/stop_control`，`std_srvs/srv/Trigger` | 两种停止组合键或退出后的身体停止请求 |

本机 `RobotClient.init_control()`/`stop_control()` 的 H1-2 分支没有等待 `call_async()` 响应，所以本脚本复用其 service client、显式等待并检查响应。保留参考的两阶段使能结构，同时避免把请求发出误当成响应成功。

本机 bridge 实际忽略启动请求中的 `default_kp/default_kd`，启动过渡增益取 bridge YAML；进入 policy 后，腿部和腰部 PD 取绑定模型 YAML，双臂 PD 取 `config.yaml` 的 `arm_pd`。bridge 响应的 message 文案即使包含 invalid size，也应结合 success 和严格维度校验判断，不能只看该固定文案。

默认角、腿部及腰部 PD、遥控源和 yaw 上限取 `policy_config` 的绑定 profile，并核对 ONNX SHA256、关节顺序、50 Hz 周期和名义腿角；不再从旧的随机化状态或独立 initial_upper 覆盖默认姿态。双臂策略运行时参考 Unitree XR Teleoperate：双侧肩 pitch/roll/yaw 和肘 `Kp=140, Kd=3`，双侧腕 roll/pitch/yaw `Kp=50, Kd=2`。手动示教时双臂 Kp 暂为 0，Kd 保持上述值；退出示教后恢复这组增益。该增益适配本控制器的效果尚未真机验证，切换后首次使用应在可靠支撑、低速和可立即停止的条件下逐步验证。角度单位 rad，顺序为左腿 0:6、右腿 6:12、腰 12、左臂 13:20、右臂 20:27。

也保留参考客户端的单独 L1/R1 辅助动作：身体客户端未进入已启动状态时，L1 请求 ready position、R1 请求 zero position，二者都会实际改变身体姿态，但不启用 policy；已启动状态下仅提示先停止，不切换姿态。本脚本单一解析遥控，不再同时调用客户端的隐式遥控回调，避免一组按键发送两次请求。

## 手眼标定接口

`config.yaml` 已接入 `session_01` 的右腕实机标定结果：

```yaml
hand_eye:
  reference_body: right_base_link
  camera_frame: right_color_optical_frame
  translation: [-0.06648635182082098, 0.05415479946742142, -0.019428904356160855]  # 米
  quaternion_wxyz: [0.720771444213905, -0.11813794027350467, 0.15494742900387665, -0.6652242077065627]
```

方向是 `T_right_base_link_camera_optical`，把相机坐标变换到右手根坐标。不要用其逆变换，也不要复制仿真的 `rgbd.yaml` 标定值。
标定采集使用 `right_ankle_roll_link` 作为求解时的 base，但求解结果 `T_hand_optical` 仍是右手到相机的固定变换。运行时由实测关节计算 `T_pelvis_hand`，输出骨盆系结果；不能把结果当作固定的右脚到相机变换。经右脚中转的 FK 链应与直接骨盆到手链一致；坐标计算一致不代表实物标定精度已验证。
该结果的留出帧最大闭合误差为 7.68 mm、0.46°，尚未进行独立复测；首次抓取应在可靠支撑、低速、可立即停止的条件下验证。

变换链为 `T_foot_object = inverse(FK_pelvis_foot(q_at_image_time)) × FK_pelvis_hand(q_at_image_time) × T_hand_camera × T_camera_object`。观察结果与锁定抓姿以 `right_ankle_roll_link` 为参考。筛选时用当时关节计算右脚到骨盆和躯干变换，并转换为 cuRobo 的躯干系输入；执行阶段使用筛选时固定的骨盆系目标，不再随关节反馈重新换算。IK 对齐 `right_palm_force_sensor`。此方法假设基座及右脚相对场景稳定，没有右脚接触或滑移检测；工作空间边界及观察相机配置仍以骨盆系定义。`right_open/right_closed` 单独配置 Inspire `[0,1]` 值，小指、无名指、中指、食指、拇指弯曲、拇指旋转；不是模板里的 rad 手指角。

## 接入既有 FoundationPose

在独立感知环境运行真实 RGB-D 和现有 tracker。不要在站立控制循环运行 GPU 感知。以下使用配置中的右腕相机话题：

```bash
eval "$(pixi shell-hook --manifest-path /home/lnln/pose_tracker_ros2/pixi.toml --shell bash --locked)"
export UNITREE_NETWORK_INTERFACE="实际连接机器人的网卡名"  # 按本机配置
source /home/lnln/sim/newton_h1_2_scene/deployment/bridge/setup_unitree.sh
source /home/lnln/pose_tracker_ros2/install/local_setup.bash
ros2 launch pose_tracker_bringup tracker.launch.py \
  image:=/camera/right/color/image_raw \
  depth:=/camera/right/aligned_depth_to_color/image_raw \
  camera_info:=/camera/right/color/camera_info
```

每次启动 tracker 默认弹出相机画面：等待模型加载后，用鼠标左键框住纸盒，点击“确认框选”；按 `R` 重选。窗口自动为 `block` 注册纸盒 mesh 并提交 SAM2 框，不再需要手动调用 ROS 服务。`manual_prompt:=false` 可关闭窗口；其他物体可通过 `manual_object_id:=... manual_mesh_path:=...` 指定。真机配置的 `auto_prompt_enabled` 已关闭，避免自动框选覆盖人工选择。

SAM2 的服务使用服务处理时最新的图像，并非窗口冻结的图像；拖框和确认期间应保持相机、机器人和物体静止。如果所选画面已经超过 5 秒，窗口会要求重新框选。需要桌面图形环境；关掉窗口不会关闭 tracker。只有重启 tracker 才会自动弹出新窗口。手动框选不等于识别准确；`OBSERVE` 一旦收到可信位姿会自动继续后续抓取，现场须防止意外运动。

本脚本只接受 `/pose_tracker/object_poses` 中 id=block、TRUST_OK、tracking、held_frames=0 的测量。按要求不再按位姿 age 拒绝测量；仍需用图像时间匹配缓冲区内的关节状态。感知、bridge 和控制脚本必须使用一致的 DDS domain/网卡。

PC5 已配置向控制电脑的 chrony 服务对时；原临时补偿 1.06 秒已设为 0。两台系统时钟的偏差曾测得约 11 ms，但相机时间戳尚需在相机正常发布后核验。`camera_stamp_offset_sec` 用于历史关节状态匹配，不修改 ROS 消息或系统时钟；不要在未测量相机时间来源时随意设置固定补偿。`sync_tolerance` 只限制与关节历史的时间差，不能证明两个时钟或传输延迟准确。

进入 policy STILL 后按 X：检查已有有效手部数据 → 张手 → `MOVE_TO_OBSERVE`（右臂移动到观察目标）→ `OBSERVE`（等待可信视觉）→ 预抓取 → 下降 → 渐进闭手 → 抬起 → 持续保持。再次按 X 或按 B 可取消；不会自动松手。重复触发需要新按下沿，不会因为一直按住 X 而反复开始。

观察及抓姿筛选阶段，右拇指弯曲和旋转通道的目标均为 1（归一化最大值）；观察未识别到目标时继续保持，不再自动折叠拇指。抓姿选定后的手形准备及 PREGRASP 阶段，拇指弯曲（pitch）通道目标为 1，旋转通道使用所选抓姿的目标；进入 DESCEND 后使用所选抓姿的张手目标。指令按既有限速变化，命令到位不证明实物到位。通道方向和实际效果尚需实机验证。

真机 `config.yaml` 的观察目标取自 2026-11-20 现场摆好的姿态：机器人关节实测值经模型 FK 和现有手眼标定换算为骨盆坐标系下的右腕光学相机位置和完整四元数，采集记录见 `observation_pose_real.json`。当四元数存在时优先使用它，旧的 look-at 值不再决定朝向。仿真配置未修改。现有 OBSERVE_PREPARE 仍先经过原准备姿态，随后 IK 移向记录的相机目标；不同腿腰姿态可能导致的实际手臂解和路径不同，且未进行实机路径、线缆及桌面碰撞验证。

### 仿真与真机的当前差异

仿真通过 `tracker_services/get_object_pose` 取得物体位姿，并使用仿真任务的候选抓姿、路径检查和重试逻辑。真机订阅 `object_poses`，后台选择双抓姿及对称候选并用增量 IK 执行；未接入仿真的碰撞检查和失败重试，不能认为两个流程已经等价。真机抬升结束也不代表物体已抓牢。

当前纸盒配置对象尺寸 `[0.085, 0.140, 0.105]` m，分别是夹持宽度 X、长度 Y、高度 Z；FoundationPose 模型也须使用相同坐标约定的 `paperbox_85x140x105.obj`。旧 `ftp_right_migrated.json` / `ftp_right_upright.json` 使用 75×160×70 mm，不能直接用于该纸盒。双模板选择已接入，但 `--execute` 仍不是完整仿真流程。

当前目标已确认为纸盒。`config.yaml` 使用已为纸盒建立的 `ftp_right_paperbox.json`；其 `object_size_m` 会与模板中的尺寸对照，配置尺寸错误时离线检查和启动会失败。该检查不能检查 FoundationPose 运行时实际注册的 mesh，仍需人工核对。手指参数仍未在真机纸盒上校准，纸盒配置不是完整真机抓取实现。

对 `ftp_right_upright.json` 使用既有抓姿编辑器迁移到纸盒后，进一步调整并保存为 `ftp_right_paperbox_upright.json`。该候选通过单手仿真，但整机仿真尚未成功：增量 IK 停在 SAFE_LIFT，一次求解对照在 CLOSE 未形成稳定对向接触。候选不应部署真机；详细测试和复现命令见 `newton_h1_2_scene/docs/paperbox_grasp.md`。

`../../scripts/preview_grasp_selection.py` 是独立离线预览，直接加载仿真的 `paperbox_two_grasps` 配置并调用同一个候选生成、IK 和碰撞选择器；它不发送 ROS 命令，也没有接入真机控制。输入 JSON 要包含 `joint_positions_rad`（27 维）、`pelvis_position_world`、`pelvis_quaternion_wxyz`、`object_position_world`、`object_quaternion_wxyz`；坐标均须使用仿真世界坐标。运行：

```bash
source /home/lnln/sim/newton_h1_2_scene/deployment/bridge/activate_ros2.sh
python /home/lnln/sim/newton_h1_2_scene/scripts/preview_grasp_selection.py /path/to/simulation_state.json
```

预览使用仿真桌面，不能用于真机碰撞放行。将同一选择逻辑真正接入前，需要真实桌面的尺寸、位置和方向，以及实测机器人状态与桌面处于同一坐标系；仅有桌面高度不够。预览通过不等同整机抓取成功，尤其第二个模板此前未通过整机仿真。

`sim_selector_real.py` 将实测骨盆系状态转到重力对齐坐标，使用仿真模型生成纸盒
候选目标，再由独立进程中的 CPU MuJoCo `ArmIK.solve` 逐个求解并检查目标位置、
姿态误差和关节限位。当前真机筛选器不做碰撞、路径采样或抓取成功判断；
返回数据中的 `inf` 是未检查间隙的占位值，不表示安全距离。
观察后进入 SELECT_GRASP，成功后进入手形准备和 PREGRASP，失败进入 FAULT_HOLD。
进程可预热并复用模型，取消时终止旧任务；这不改变真机控制循环的状态和命令检查。

取消抓取、停止身体控制或重新启动抓取时，脚本会终止旧筛选进程并丢弃旧任务；新一轮观察后重新创建进程和筛选任务。终止与进程回收在后台完成，不等待旧筛选计算结束。

仿真保存抓姿路径包括定位及准备、INITIAL、ELBOW_OPEN、SAFE_LIFT、ABOVE_OBJECT、DESCEND、CLOSE、TEST_LIFT、LIFT 和 HOLD，失败时还有重新观察和重抓分支；实际视觉配置可能跳过部分准备阶段。仿真对 CLOSE 和 TEST_LIFT 的判断使用仿真接触和物体运动数据，真机现有接口没有等价的已验证接触判据，不能直接用时间结束替代接触成功。

识别其他物体时需要匹配该物体 mesh 坐标系、尺寸和手部位姿的抓姿模板，并配置该物体实际的 Inspire 开闭目标；仅修改 object_id 不能完成适配。手眼标定必须与实际使用的右腕相机、安装状态和 optical frame 匹配，并应独立复核。

如果 X 后停在 OBSERVE，程序每 5 秒最多打印一次当前视觉等待原因（原因变化时立即打印）。可在控制电脑已加载 ROS 环境的终端只读检查：

```bash
ros2 topic info /pose_tracker/object_poses --verbose
ros2 topic echo /pose_tracker/object_poses --once
```

核对消息 frame_id 是否为配置的 `right_color_optical_frame`，目标 id 是否匹配，状态是否为 tracking、trust 是否为 TRUST_OK、held_frames 是否为 0，以及图像时间与控制电脑时间是否一致。低层状态没有硬件时间戳，控制器用接收时间近似配对，最大允许误差见 `sync_tolerance`；定时硬调整系统时间也可能干扰配对。

## 故障与实现范围

观察阶段等待有效视觉位姿；选择结果锁定在右脚系，后续 PREGRASP 和 DESCEND 不再依赖持续视觉更新。无效手部数据或 IK 错误仍可能停止抓取更新、冻结实测腰臂目标，腿部策略继续。B 可取消回默认，重试需要重新按 X。按现场要求，抓取阶段不再因等待超过 30 秒或 IK 计算超过 100 ms 自动退出；未完成的 IK 会继续等待，完成的当前阶段结果不按延迟丢弃。基础数值有效性检查及既有 bridge 保护仍保留。启动前等待接口/反馈不会因 debug 等待超时退出；debug 等待中不发送运动命令。停止请求超时会报告未知状态，不会自动恢复 policy。

按现场要求，X 抓取不再检查手部反馈时效或 lost 计数是否变化，但仍要求至少收到一组有效的 12 通道手部位置。程序会继续使用最后一次位置；张手阶段在计算的命令目标缓慢变化到预设值后继续，不再等待反馈确认，因此不能据此判断手指已经实际张开。填好标定不等于标定精度已验证。

保留既有 339 维/12 输出/50 Hz actor，IMU 观测使用 torso frame，reaching_active 与 X 的目标跟踪使能同步。身体只有一个最终发送点。右臂在线使用现有 ArmIK，双臂重力前馈只加一次，关节目标限速 0.3 rad/s。

执行增量 FK/IK 使用 MuJoCo 运动学和重力计算，没有物理仿真。抓取目标由右脚系换算后固定在筛选时的骨盆系，抬升目标在闭手时固定；基座、右脚或物体移动时不能自动修正目标，当前没有右脚接触检测。没有世界定位、真实障碍物地图、完整桌面避碰或抓牢检测。LowState 无 ROS header，按接收时间缓存近似匹配图像时间，默认误差上限 50 ms；不等同硬件同步。最终抬升完成不证明抓牢。

Bridge CRC 修复和构建统一见 [构建说明](../bridge/README.md)。

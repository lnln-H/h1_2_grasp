> 历史抓取记录，仅供追溯。当前操作、任务目录、参数和验证状态以 [日常启动](../DAILY_STARTUP_TMUX.md) 与 [系统架构](../ARCHITECTURE.md) 为准。

# 真机抓取接口

> 当前任务目录架构和日常操作以 [系统架构](../ARCHITECTURE.md)、[启动文档](../DAILY_STARTUP_TMUX.md)、[控制](../../grasp/CONTROL.md)、[示教](../../grasp/TEACHING.md)、[视觉](../../grasp/PERCEPTION.md) 和 [任务目录](../../grasp/tasks/README.md) 为准。下文保留旧 `--config`、自动提示和历史调试记录；其文件路径、模式及参数不一定是当前任务活动值。

日常分终端命令及遥控顺序统一见[真机运行](../../README.md)。本目录只做真实观测、操作员门控和硬件命令适配；任务核心位于 `src/h1_2_wbc/tasks/grasp/`。

启动时可用 `--policy` 选择 `sim` 下的迭代版本，例如：

```bash
bash newton_h1_2_scene/realworld/grasp/run.sh --policy 21007 --execute
```

编号对应 `sim/h1_2_policy_21007_nominal/policy_model_21007.onnx`，并加载同目录同名 YAML；也可传入 ONNX 绝对路径（相对路径以 `newton_h1_2_scene` 为基准）。省略参数时使用配置中的默认策略。更换策略需停止并重新启动进程；`--pose-debug` 同样支持该参数。

## 真机观察与抓姿示教

### 银色物块（100 × 45 × 73 mm，桌面90 cm）

银色物块使用 `config_silver_block.yaml` 和 `tuning_silver_block.yaml`，识别 ID 与资产均为
`silver_block`，自动提示关闭，沿用手动框选服务。纸盒的 `config.yaml`、`tuning.yaml`、
`tuning_taught.yaml` 及原捕获文件保留。新物块的示教覆盖写入
`tuning_silver_block_taught.yaml`，不会覆盖纸盒示教。质量和摩擦尚未实测，仅为模型占位值。

停止旧抓取/示教控制进程并妥善处理机器人支撑后，从项目根目录启动：

```bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 UNITREE_NETWORK_INTERFACE=enxec1ac310d01d
bash newton_h1_2_scene/realworld/grasp/run.sh --pose-debug \
  --config /home/lnln/sim/newton_h1_2_scene/realworld/grasp/config_silver_block.yaml --execute
```

按下文遥控顺序使能并到观察位，再在现有识别窗口按 R 重新框选整个银色物块，
使本轮观察获得新的手动提示/识别帧。等“物体位置已记录”后，按住 L2+Y 示教、松键，
第二终端分别保存预抓取和抓取（物体与支撑脚不移动）：

```bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 UNITREE_NETWORK_INTERFACE=enxec1ac310d01d
bash newton_h1_2_scene/realworld/grasp/run.sh --pose-debug --save-pregrasp
bash newton_h1_2_scene/realworld/grasp/run.sh --pose-debug --save-grasp
```

保存命令发给正在运行的示教服务，物体和输出文件由该进程配置决定。新物块不预置手臂抓姿；
完整保存两种姿态后才可进入正常抓取。闭手角度暂从原有手型保留为显式初值，
可在 `tuning_silver_block.yaml` 的 `task.grasp_hand_closed_targets_rad` 调整，尚未验证夹持效果。
退出示教后，使用同一个新配置启动正常任务：

```bash
bash newton_h1_2_scene/realworld/grasp/run.sh \
  --config /home/lnln/sim/newton_h1_2_scene/realworld/grasp/config_silver_block.yaml --execute
```

恢复纸盒时省略 `--config`；如需恢复纸盒自动框选，将原 `tuning.yaml` 的
`real_grasp_tuning.auto_prompt_enabled` 改回 true 后重启。不要同时启动两个身体控制进程。

使用独立调试脚本 `pose_debug.py`，仍从统一入口加载环境。已有 bridge、Inspire、相机及 FoundationPose 按原方式启动；停止其他抓取/标定控制进程。以下命令均在 `/home/lnln/sim` 执行，多个终端使用相同 ROS domain 和网卡环境。

```bash
# 调试进程
bash newton_h1_2_scene/realworld/grasp/run.sh --pose-debug --execute
```

进入 debug 后仍按原遥控启动顺序：`L2 + START`，等待默认位过渡结束，再按 `L1 + R1 + A` 启用站立策略。程序按限速移动右臂到保存的观察位，双手始终五指最大张开、拇指转向手心到模型上限（归一化通道 `[1,1,1,1,1,0]`，从反馈限速过渡）。身体和手部反馈新鲜时，经过原有0.5秒等待后请求当前代次的新鲜 FoundationPose 帧，不等待实测观察关节误差、双臂速度或手型误差达标。接受有效位姿后输出“物体位置已记录”，保存 `taught/observed_object.json`，保持手臂；**调试程序不会创建或执行 GraspTask，不下降、不闭手、不抬升**。

- 按住 `L2 + Y` 0.5秒：双臂14关节 Kp=0，保留原 Kd 和按实测关节/IMU计算的模型重力前馈。腿部继续站立策略，腰部保持 PD；双手继续固定张开，不作手指柔顺示教。
- 松键：取新鲜实测双臂角度恢复原 PD。若身体反馈过期，保持双臂 Kp=0、停止使用过期重力前馈，等新鲜反馈后再恢复。
- `B`：停止观察/移动，保持当前实测手臂。
- `X`：限速返回当前保存的观察位，重新请求并替换物体记录。不会触发抓取。`A` 不启用行走；`Y` 单键不进入手眼标定。
- 原停止控制组合键仍有效；Ctrl+C 请求停止身体控制。

在**第二个终端**执行以下命令保存（仅发保存服务请求，不创建新的身体/手部发布者）：

```bash
# 记录物体后，示教到预抓取姿态、松键，再保存
bash newton_h1_2_scene/realworld/grasp/run.sh --pose-debug --save-pregrasp

# 识别并记录物体后，按住示教、调整右臂到抓取姿态、松键，再保存
bash newton_h1_2_scene/realworld/grasp/run.sh --pose-debug --save-grasp
```

两种保存都要求先记录物体、已松开示教键、新鲜身体和手指反馈及命令所有权有效；示教模式观察记录和保存不检查实测关节角是否超出命令限位，也不检查双臂速度或手型目标误差。发送端的指令限位裁剪、限速和非法数值过滤保留，正常抓取检查不变。预抓取和抓取各自保存 `T_object_wrist = inverse(T_pelvis_object) @ T_pelvis_wrist`，包括来自模型 FK 的完整平移及旋转；不保存为固定观察关节位。程序启动观察仍使用原有观察位配置。全部27关节和12手指通道另随捕获文件留存。正常任务的闭手目标从当前活动模板及覆盖配置保留，调试中张开的手不会被误存为闭手终点。

调试入口关闭身体/手指反馈的显式长度、NaN/Inf 和手指归一化范围检查。正常抓取入口保持原有反馈检查；共用计算库、发送接口及外部 bridge 自身的校验仍按各自实现执行。

先记录物体，再拖动手臂；在此期间**物块和支撑右脚须保持不动**。记录使用右踝系固定，保存时根据新实测腿部 FK 转回骨盆系，避免相机随手臂移动后误带动物体。物块或支撑脚移动后必须按 X 重新观察，旧记录无法自动验证这种移动；重启调试进程也必须重新识别，不能沿用磁盘旧记录。

捕获写入 `taught/pregrasp_*.json` / `taught/grasp_*.json`。同一轮物体记录下两种姿态都保存后，生成 `taught/pair_*.json` 并原子更新独立的 `tuning_taught.yaml`；只保存一个时提示等待另一姿态，不激活不完整姿态对。按 X 重新观察或重启调试后，需重新保存两种姿态。保留旧覆盖文件备份，原 `tuning.yaml` 和旧模板不改写。新姿态对关闭旧模板的位置补偿和向上翻面归一，启用原有的0°、Z180°、X180°、Y180°四种对称候选。每个候选对预抓取和抓取使用同一物块局部变换，保持示教的相对关系。共同任务随后移动到抓取位，抓取运动指令完成后才允许闭手；抬升流程保持原样。

退出调试后，重启正常抓取进程加载保存结果：

```bash
bash newton_h1_2_scene/realworld/grasp/run.sh --execute
```

正常任务每次重新识别物体后，分别使用 `T_new_object @ T_object_pregrasp` 和 `T_new_object @ T_object_grasp` 生成两个目标，按预抓取 → 抓取 → 闭手执行；适用于同一物体资产的其他位置和朝向，IK 能否到达仍受机器人工作空间限制。覆盖仅真机加载，仿真不加载。需要恢复原调参时，将 `tuning_taught.yaml` 改名移出该文件名后重启正常任务；捕获 JSON 可保留。

真机 `task.pregrasp_dwell_seconds=4.0`：沿用现有运动完成判断，在预抓取运动指令完成后单独计时、保持4秒，再发送抓取目标。去预抓取位的运动时间不计入这4秒；不增加实测到位或其他检测。

视觉坐标轴对齐与抓姿候选复用同一套物块局部对称变换。相机位置取本轮首次可信识别的图像时刻 FK，固定在支撑右脚系内，并转换到共同任务坐标系供选姿使用；不跟随之后手腕相机的移动，新一轮观察重新取相机位置。共同选姿在原有可用候选中，优先选择“抓取点→预抓取点”与“物块→识别相机”同向的一侧，再按原有 IK 收敛、关节超限量、手腕旋转/关节运动等评分选择，不再只执行视觉端预选的单一分支。相机侧只参与排序，不新增拒绝位姿的检测。中心、原有跳变判断和4秒预抓取停留不变。现有姿态对无需重新保存；此规则不要求对应纸盒同一个物理面。

## 文件

| 文件 | 职责 |
| --- | --- |
| `run.sh`、`real_grasp.py` | 环境加载、ROS、遥控、站立策略、唯一身体发送点 |
| `task_adapter.py` | 实测快照 → TaskState → 共同 GraspTask → 身体/手部目标 |
| `grasp_core.py` | 配置、策略绑定、FK、手眼变换和重力前馈 |
| `operator_control.py`、`calibration_motion.py` | 使能/取消/示教、标定点位 |
| `auto_prompt_geometry.py`、`auto_prompt_ros.py` | 自动框选、网格注册、SAM2 服务及请求代次 |
| `config.yaml` | `grasp_program`、硬件、标定、网络和话题绑定 |
| `tuning.yaml` | 仅真机微调：位姿偏移、手型、IK、时长及执行设置；不影响仿真 |
| `observation_pose_real.json`、`chest_ready_pose_real.json`、`REFERENCE.json` | 实测姿态与来源记录 |

## 共同流程与坐标

- `grasp_program: paperbox_upper_body_foundationpose` 选择共同 profile；观察、选姿、下降、闭手、试提、抬升和重试只实现一次。
- `--ik-method cartesian_interpolate` 选择 XYZ 直线＋姿态 SLERP；`solve_then_interpolate` 为关节空间。真机活动值在 `tuning.yaml`，命令行参数优先。
- 真机当前允许腰 yaw 与右臂七关节共同参与 IK；开关为 `tuning.yaml` 的 `controller.ik.allow_waist`。启用时腰部目标与双臂共用真机限速发送路径，关闭时不发送任务腰部目标。长 IK 在单 worker 中运行；身体发送与限速独立，取消后旧 generation 的结果不下发。
- 抓取 IK 的腰 yaw 范围为 ±30°，真机发送限速沿用 `max_arm_speed`（当前 0.45 rad/s）。启用腰部时，收尾的 `FINISH_LOWER` 将腰部与右臂一起限速返回站立默认角度，当前腰角为 0°；完成判断包含腰部发送指令。实测到位检查仍服从原开关。
- 私有 MuJoCo 模型只用于 FK/IK，不推进物理、不提供虚构物体或接触测量。
- 真机测试关闭 MuJoCo 几何碰撞、运动路径/手指接触限制和 RRT-Connect 重规划；仿真保留原有检查。共同任务和 IK 代码不分叉。
- 初始化建立 `task_ground`：右踝水平投影为原点、脚底 Z=0、重力向上；后续以不滑动的右脚为锚更新骨盆。
- 图像时刻与 LowState 接收历史近似匹配，经 `T_hand_optical` 转到任务系。只接受观察位停稳、本轮自动提示后的新鲜图像；取消清空本地请求与缓存，不能撤回服务端已开始的计算。
- `upright_symmetric_cuboid=true` 时只修正长方体上下等价朝向，保留中心、倾斜及绕 Z 的双候选。

## 单位和保持逻辑

手指目标为 rad，Inspire 通道为 `[0,1]`；每手顺序为小指、无名指、中指、食指、拇指屈曲、拇指旋转，按 `angle=upper-normalized*(upper-lower)` 转换。
当前整机接近阶段伸直屈曲关节、使用候选拇指角；闭合终点读取抓姿文件，接触后使用实测角度加预载保持。仅真机 `tuning.yaml` 的两组抓姿保留 −35 mm Z 偏移；仿真无此补偿。独立手成功不等于整机成功。

准备手型和闭合终点可在真机 `tuning.yaml` 的 `task.grasp_hand_open_targets_rad`、`task.grasp_hand_closed_targets_rad` 按活动关节名覆盖；单位 rad，空映射保持现有模板逻辑，真机预检和执行读取同一覆盖值。完整说明见[真机抓取调参](../../grasp/tasks/README.md)。

## 反馈与故障

| 模式/状态 | 含义 |
| --- | --- |
| `contact_and_lift` | 加载接触、物体跟随和持续保持满足后报告 verified 成功 |
| `attempt_only` | 当前真机模式，只执行动作，到 `HOLD_UNVERIFIED`，不设置 success |
| `FAULT_HOLD` | 冻结实测腰臂并停止手部发布，站立策略按门控继续 |
| `[ABOVE_OBJECT diagnostics]` | 到位判断开启时显示阻塞项；真机当前为 `feedback_checks_disabled`，仍打印实测误差 |

真机适配器设置 `geometry_checks_enabled=false`、两项 `execution_*_clearance=null`、`object_replanning.enabled=false`。观察/胸前准备的桌面扫掠检查也跳过。MuJoCo 保留用于 FK、IK、坐标变换和动力学补偿；不以其碰撞距离或接触结果阻止动作。真机仍为 `attempt_only`，不等待模型接触来认定抓牢。
当前真机启用驱动/发布者数量和命令所有权检查（`interface_checks_enabled=true`）。身体反馈超过 0.25 秒时跳过该控制周期，不使用旧状态推理；当前 `hold_last` 策略会等待新反馈，期间 bridge 可能因指令超时停止输出。关节限位、指令限速和非法数值过滤保留；取消后旧任务结果照常丢弃。

跨机自动框选如需启用：PC3 launch 的 `tracker_mesh_directory` 指向 PC5 上的网格目录，须先在 PC5 用同一物体目录配置生成对应 OBJ；FoundationPose 在 PC5 读取该路径。手动框选沿用窗口指定的 PC5 网格路径。

## 右脚底参考坐标与 IK

FoundationPose 原始话题为相机光学坐标。真机按图像时刻的实测关节先计算骨盆下的物体位姿，再转换到 `task_ground`。该坐标系原点是启动时右踝在脚底支撑面的竖直投影，Z 轴沿重力反方向；日志中的物体位姿以此为参考，标记 `frame=task_ground`，单位米，四元数 wxyz。

真机与仿真的共同 `UpperBodyArmIK` 将 `task_ground` 目标转换到骨盆下，并以同一坐标系计算位置误差、旋转误差和雅可比。腿和浮动基座不参与求解；腰部是否参与仍由原有配置决定。坐标变换假设右脚固定，视觉转换使用图像时刻的关节位置。

`DESCEND` 按实测 `grasp_site` 与抓取目标的位置距离判断：误差 ≤1 cm 立即进入 `CLOSE`；否则下降阶段累计满5 s也进入 `CLOSE`。不再以2.5 s最短等待、姿态误差、关节跟踪误差或速度作为闭手切换条件。参数为 `task.descent_close_position_tolerance=0.01`、`task.descent_close_timeout=5.0`，由真机与仿真共同任务使用；IK与指令层的限位、限速及数值检查继续保留。

纸盒抓取目标另沿物体局部 X 轴向骨盆一侧退2 cm（`task.grasp_object_x_retreat_m=0.02`）。根据物体 X 轴与物体到骨盆方向的点积选择正负，各对称抓取候选使用相同物理位移；姿态不变，原 −35 mm Z 偏移继续叠加。真机与仿真使用同一目标生成逻辑。

身体目标在唯一发送点按外部 bridge 的27关节 `q_min/q_max` 做 `np.clip`，有限值超限时继续执行并节流打印关节名、原值和裁剪值。实测关节反馈不裁剪，只校验维度和有限性，避免真实反馈越界被误当成目标错误；NaN/Inf仍拒绝。bridge 源码和限位配置不改动。

真机 `hand_feedback_checks_enabled=false`：手指反馈缺失或异常不再阻止抓取；无效数据丢弃，不写入模型。模型优先使用最后有效反馈，无反馈则使用上次命令，首次使用12通道张开值1。观察位不等待手指角度误差收敛；`CLOSE` 到 `close_seconds` 后开始试提，不等待手指读数到位。有效反馈仍保留订阅，不能据此认定夹持成功。仿真默认继续启用手指反馈到位检查。

按 X 关闭抓取或按 B 复位时，执行共同收尾序列：`FINISH_OPEN`（张开右手并保持右臂）→ `FINISH_OBSERVE`（回到保存的观察关节位）→ `FINISH_LOWER`（右臂回到站立默认位）→ `STAND`。不重新请求 FoundationPose；手指反馈检查关闭时按命令张开时间等待，当前限速0.25/s至少等待4 s。真机目前按关节指令插值完成推进观察位/放下，不等待实测关节误差与速度。重复结束请求不打断收尾，停止身体控制仍立即执行，不强制等待此流程。

真机 `execute_unconverged_ik=true`：UpperBodyIK 达到迭代上限或停滞时，使用返回的有限、限位内关节结果继续执行。日志保留 `[IK] Continuing with unconverged ...` 及误差，不代表成功到达目标。不能产生有效关节结果的 IK/视觉任务失败仍会暂停抓取。

真机 `motion_feedback_checks_enabled=false`：观察、预抓取、试提、抬升和收尾不再因实测位置/姿态/关节误差/速度未达标而等待；按指令插值完成和原有阶段计时推进。关节路点按 `max_arm_speed`（当前0.45 rad/s）和经过时间插值，并等待部署发送端的限速目标走完，避免内部目标先到终点就立即结束。这里确认的是发送指令完成，不代表实测机器人已经到位。收尾请求打印 `[grasp] finish requested: ...`，区分 `TOGGLE_GRASP`、`RESET` 和运行中的 `ENABLE_POLICY`。 收尾复用当前共享任务的 FK 模型和 IK 实例，等待正在运行的更新返回后，用新的测量快照进入共享收尾流程；取消前的旧抓取结果不再应用，不在收尾切换时重新加载配置或编译模型。共享位置标准为 3 cm，与预抓取 IK 一致；仿真仍默认开启实测到位判断。

`runtime_error_policy=hold_last` 将运行期意外异常转为跳过周期、回退本地身体/手部目标并重试，打印 `Cycle skipped; keeping last valid targets`。无效数据仍不用于生成指令；该策略不取消人工停止，也不把失败的启动服务响应当成成功。初次尚无有效反馈时等待初始化，bridge 内部行为保持原样。


抓姿排序由真机、仿真共同使用 `planning/grasp/selection.py`：先按抓取终点 IK 是否收敛排序，收敛候选优先；同组内先比较超限量，再取总分最小者。总分保留原姿态变化、IK残差及模板偏置，再加关节运动量与关节极限软惩罚。这些项仅影响排序，不新增检查、不淘汰候选；全部未收敛时仍按原有未收敛执行配置参与选择。

关节运动量为每个求解关节相对当前实测角度的变化除以该关节活动范围，取均值加最大值，权重 `pose_selection_joint_motion_weight=1.0`。极限惩罚对落在上下限附近10%区间内的关节，以归一化接近程度的平方求均值，权重 `pose_selection_joint_limit_weight=2.0`；到边界仍是有限分数。可动腰部启用时纳入同一评分。候选及选中日志打印 `converged`、`joint_motion`、`joint_limit`，详细诊断另保存各项加权贡献。


抓姿排序现为：①已收敛优先；②同一收敛组内按关节超限量升序（未超限为0）；③再按总评分升序。超限量为各关节超出下限/上限的角度除以对应活动范围，再求和，不作淘汰或停止条件。真机评分使用IK限位与现有bridge命令限位的交集，仿真使用IK限位；不改变求解限位或发送前clip。关节极限软惩罚权重由0.5提高至2.0（4倍），其余公式不变；若IK已保证候选在范围内，超限量均为0，继续比较强化后的总评分。日志新增 `limit_excess`。


观察时若切换到 `thumb_folded` 并取得有效物体位姿，先进入 `VISION_OPEN_THUMB`：保持当前手臂位置，将 `right_thumb_2_joint` 屈曲目标恢复到张开下限，拇指转向保持原值。按当前屈曲量和手指指令限速计算张开等待时间，另加0.1 s，再执行胸前/准备位（若启用）及抓取接近。原本张开手型直接进入原流程。两端共用阶段逻辑；真机把归一化限速换算成该关节rad/s，仍不等待手指反馈检测。


自动框选重试不再固定每5 s重置跟踪：SAM2成功响应后起算，`auto_prompt_initial_wait_sec=30.0` s内保留当前提示等待FoundationPose可信位姿；持续没有有效结果才重新框选。第二次及后续响应使用 `auto_prompt_retry_wait_sec=60.0` s等待间隔。期间若恢复有效位姿，连续丢失计时清零；单次短暂空结果不会立即重新初始化。尚未返回的服务请求不重复提交。
上述参数位于 `tuning.yaml` 的 `real_grasp_tuning`；`task.vision_observe_timeout=90.0` s为每种手型的整体观察上限，仍会在耗尽时按原有流程换手型或失败，手动取消/重新开始仍立即生效。日志 `keeping current prompt` 表示等待初始化，`reacquiring once` 表示等待耗尽后重试。这里只提供更长的有界等待，尚未使用服务端“初始化完成”状态确认；不保证解决错误分割或深度缺失。视觉帧新鲜度和代次限制保持原样。修改后重启真机抓取程序加载，不改bridge或识别服务。

当前平腕偏好：`migrated` 模板偏置为0，`upright` 为0.25；条件接近时倾向选择平腕，保留两组模板各自的原姿态、Z180°、X180°、Y180°候选，共8个。收敛和超限量仍先于总分排序，不强制选择平腕。


纸盒候选现在每个模板生成4种物体局部对称变换：Z轴0°（原姿态）、Z轴180°、X轴180°、Y轴180°，两组模板共8个。`task.symmetry_flip_axes=[x,y]` 控制新增分支；设置为空列表可恢复仅Z轴候选。X/Y旋转同时作用于保存的物体局部抓取位置和手掌旋转，从物体+Z侧生成−Z侧抓取；不增加90°换尺寸面候选。真机和仿真共用生成与评分代码，继续按收敛、超限量、总评分排序，平腕模板偏好不变。日志标记 `symmetry_axis=x/y/z` 和角度；仿真结果新增 `object_grasp_symmetry_axis/degrees`，旧 `object_z_symmetry_degrees` 对X/Y分支留空，避免误标。

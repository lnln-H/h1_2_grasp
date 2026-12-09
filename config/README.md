# 配置说明

真机微调入口是 [realworld/grasp/tuning.yaml](../realworld/grasp/tuning.yaml)，单位、坐标系和作用写在注释中，使用方式见[真机抓取调参](../docs/grasp_tuning.md)。仿真使用原有 profile 和 Hydra `key=value`，不加载真机微调文件。`realworld/grasp/config.yaml` 保留硬件、标定、话题和微调文件路径。
完整启动命令见[仿真](../docs/simulation.md)与[真机](../realworld/README.md)，本页只解释参数。

## 文件位置

| 路径 | 内容 |
| --- | --- |
| `config.yaml`、`paperbox_upper_body_foundationpose.yaml` | 公共整机配置、新 IK＋视觉纸盒 profile |
| `standing_grasp.yaml`、`paperbox_grasp.yaml` | 浮动基座/站立策略、纸盒站立实验 |
| `fixed_grasp_foundationpose.yaml`、`switch.yaml` | 旧视觉抓取对照、开关任务 |
| `shared/arm_ik.yaml` | IK 与插补默认值 |
| `../realworld/grasp/tuning.yaml` | 仅真机的位姿微调、手型、时长、IK及执行设置，不影响仿真 |
| `shared/real_observation_pose.yaml`、`grasp_ready_pose.yaml` | 仿真参考观察位/胸前位；真机的可调副本独立放在 tuning.yaml |
| `controller/`、`task/` | PD、策略、任务阶段与成功判据 |
| `simulation/`、`scene/`、`perception/`、`viewer/` | 物理、场景、相机/识别、显示 |
| `editor.yaml`、`paperbox_editor.yaml`、`task/hand.yaml` | 独立手编辑器和闭合/抬升测试 |
| `calibration/`、`model.yaml`、`export.yaml` | 标定点、模型转换与导出 |

## 常用开关

| 参数 | 含义 |
| --- | --- |
| `controller.ik.method` | `solve_then_interpolate` 关节空间；`cartesian_interpolate` 任务空间（仅 upper_body）；`incremental` 原单步迭代 |
| `controller.ik.allow_waist` | 仿真由 profile 控制；真机使用 tuning.yaml 的同名键，当前 false，两者独立 |
| `task.randomize_object` / `randomize_object_yaw` | `true` 随机位置/朝向；`false` 保留场景值，朝向不一定为零 |
| `task.execute_unconverged_ik` | 是否执行有限且限位内的未收敛结果；两端各自配置，当前均 true |
| `task.grasp_pose` / `grasp_poses` | 非空 `grasp_pose` 强制单模板；否则自动选择候选列表 |
| `task.vision_return_arm` | 观察后的返回关节位；`null` 直接从观察位接近 |
| `run.episodes` / `seconds` / `seed` | 轮数、每轮仿真时间上限、采样种子 |
| `run.headless` / `realtime` / `keep_window_open` | 无窗口、实时运行、结束后保留窗口 |
| `run.render_sensors` | 在线识别必须显式为 `true`，包括无窗口模式 |
| `run.show_contacts` / `capture.stage_frames` / `capture.final_frame` | 接触显示、阶段截图、最终截图 |
| `run.output_dir` | 结果目录；启动时自动保存解析配置 |

任务空间速度为 `controller.ik.cartesian_linear_speed`（m/s）、`cartesian_angular_speed`（rad/s）；路点精度为 `cartesian_position_tolerance`（m）、`cartesian_orientation_tolerance`（rad）。关节每步上限为 `interpolation_max_step`。

## 当前纸盒 profile

- 物体 `paperbox`，完整尺寸 0.085×0.140×0.105 m，桌高 0.75 m；尺寸只改[物体目录](../assets/objects/README.md)。
- 固定骨盆、UpperBodyArmIK；仿真腰部默认参与。观察位为保存的七关节目标，`vision_return_arm=null`。
- 骨盆相对矩形中心 `[0.425,-0.20]`、半宽 `[0.125,0.15]` m，即 X=0.30～0.55 m、Y=−0.35～−0.05 m；Z 由桌面生成。
- 仿真 migrated/upright 双模板的位置偏移均为零，额外 X 退让、面法线接近量、抓取高度补偿也均为零；直接使用保存抓姿。真机的 −35 mm Z、2 cm接近、5 cm预抓取退让独立保存在 `realworld/grasp/tuning.yaml`，不用于仿真。
- 最终端点 IK 为 2 cm/15°，接近端点 3 cm/20°，试提位置 2 mm；任务空间路点另用严格容差。
- 规划位姿来自 FoundationPose；真值仅用于场景与物理评估。不开启不可达位置重采样。
- 仿真保留3 mm物块间隙检查，关闭物体绕行重规划。真机关闭这些检查及实测到位等待，设置独立保存在 `realworld/grasp/tuning.yaml`；改动真机文件不改变仿真。两端使用同一任务与IK实现，不复制算法。
- `contact_and_lift` 验证接触和物体抬升；真机适配为 `attempt_only`，到 `HOLD_UNVERIFIED`，不报告抓牢。

普通物理/控制频率为 500/50 Hz；站立腿部默认角、PD 与接口来自 ONNX 元数据。资产 XML 管几何及关节，参数文件管任务和运行；代码分工见[架构](../docs/architecture.md)。

## 物块绕行参数

`task.object_replanning.enabled=false`：当前纸盒仿真和真机均关闭绕行。仿真仍保留 `execution_object_clearance=0.003` 的原定路径检查；真机几何检查保持关闭。下面列出显式启用绕行时的参数，当前不会运行搜索。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `max_iterations` | 600 | 每次搜索的迭代上限 |
| `max_replans` | 3 | 同一阶段/目标因实测路径再次受阻而重规划的次数上限 |
| `time_limit_s` | 2.0 | 搜索时间预算；预算内无解时停止该次尝试 |
| `extension_step_rad` | 0.15 | 搜索树单次关节扩展步长 |
| `collision_step_rad` | 0.005 | 关节路径的离散碰撞采样步长 |
| `seed` | 20261125 | 搜索随机种子 |

仅显式启用时，在 `VISION_READY/SAFE_LIFT/ABOVE_OBJECT/DESCEND` 自动绕行；闭手、带载抬升和释放保留原接触规则与失败处理。
绕行使用关节空间，即使主运动方式选择任务空间插补，受阻后的替代路径也不再要求 XYZ 直线。
物体位置未知时不对虚拟默认纸盒规划；真机使用已接受视觉规划位姿。
`execution_obstacle_clearance` 仍为 `null`，没有新增桌面或全身自碰撞规划，也没有环境地图或动态障碍跟踪。
该功能只针对配置模型中的纸盒，3 mm 是离散几何判据，不保证实机真实间隙或连续无碰撞。


抓姿排序由真机、仿真共同使用 `planning/grasp/selection.py`：先按抓取终点 IK 是否收敛排序，收敛候选优先；同组内先比较超限量，再取总分最小者。总分保留原姿态变化、IK残差及模板偏置，再加关节运动量与关节极限软惩罚。这些项仅影响排序，不新增检查、不淘汰候选；全部未收敛时仍按原有未收敛执行配置参与选择。

关节运动量为每个求解关节相对当前实测角度的变化除以该关节活动范围，取均值加最大值，权重 `pose_selection_joint_motion_weight=1.0`。极限惩罚对落在上下限附近10%区间内的关节，以归一化接近程度的平方求均值，权重 `pose_selection_joint_limit_weight=2.0`；到边界仍是有限分数。可动腰部启用时纳入同一评分。候选及选中日志打印 `converged`、`joint_motion`、`joint_limit`，详细诊断另保存各项加权贡献。


抓姿排序现为：①已收敛优先；②同一收敛组内按关节超限量升序（未超限为0）；③再按总评分升序。超限量为各关节超出下限/上限的角度除以对应活动范围，再求和，不作淘汰或停止条件。真机评分使用IK限位与现有bridge命令限位的交集，仿真使用IK限位；不改变求解限位或发送前clip。关节极限软惩罚权重由0.5提高至2.0（4倍），其余公式不变；若IK已保证候选在范围内，超限量均为0，继续比较强化后的总评分。日志新增 `limit_excess`。

当前平腕偏好：`migrated` 模板偏置为0，`upright` 为0.25；条件接近时倾向选择平腕，保留两组模板各自的原姿态、Z180°、X180°、Y180°候选，共8个。收敛和超限量仍先于总分排序，不强制选择平腕。


纸盒候选现在每个模板生成4种物体局部对称变换：Z轴0°（原姿态）、Z轴180°、X轴180°、Y轴180°，两组模板共8个。`task.symmetry_flip_axes=[x,y]` 控制新增分支；设置为空列表可恢复仅Z轴候选。X/Y旋转同时作用于保存的物体局部抓取位置和手掌旋转，从物体+Z侧生成−Z侧抓取；不增加90°换尺寸面候选。真机和仿真共用生成与评分代码，继续按收敛、超限量、总评分排序，平腕模板偏好不变。日志标记 `symmetry_axis=x/y/z` 和角度；仿真结果新增 `object_grasp_symmetry_axis/degrees`，旧 `object_z_symmetry_degrees` 对X/Y分支留空，避免误标。

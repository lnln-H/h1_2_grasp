# 代码架构

两端流程：**平台观测 → 共同 GraspTask → 共同运动与 IK → 平台命令接口**。
真机不导入仿真运行器，也不推进物理。

## 目录和职责

| 路径 | 内容 |
| --- | --- |
| `src/h1_2_wbc/tasks/state.py`、`base.py` | 共同观测契约、生命周期与失败处理 |
| `tasks/grasp/task.py`、`vision.py` | 阶段调度、观察与视觉接受 |
| `tasks/grasp/planning.py`、`clearance.py`、`execution.py` | 候选预检、配置模型检查、下降/闭手/试提/抬升/重试 |
| `planning/motion.py`、`cartesian.py` | 关节命令、插补选择、任务空间直线与姿态插补 |
| `planning/joint_path.py` | 有预算的关节空间 RRT-Connect，碰撞规则由共同任务提供 |
| `planning/grasp/` | `templates` 模板变换、`selection` 排序、`context` 离线上下文、`errors` 异常 |
| `kinematics/` | `ik` 原求解器、`upper_body_ik` 新求解器、`upper_body_arm` 任务适配、`curobo_ik` 对照 |
| `control/` | PD 数学与下肢策略推理 |
| `model_builders/` | `robot` 机器人转换、`scene` 场景装配 |
| `perception/` | 手眼标定、位姿几何 |
| `simulation/envs/`、`controllers/` | 物理推进、观测、关节映射、力矩与策略适配 |
| `simulation/tasks/` | 抓取采样/评估适配、独立手和开关实验 |
| `simulation/perception/`、`runtime/`、`apps/` | RGB-D/ROS 接口、试验循环/记录、显示与录制 |
| `realworld/grasp/` | ROS、遥控、实测数据转换、硬件发送与工作线程 |
| `realworld/calibration/`、`cameras/`、`env/`、`visualization/` | 真机采集、相机、环境加载、只读显示 |
| `experiments/`、`scripts/` | 仿真薄入口与独立工具；离线标定在 `scripts/calibration/` |
| `config/`、`assets/objects/`、`grasp_poses/` | 参数、物体定义、抓姿快照 |
| `src/h1_2_wbc/assets/` | 官方机器人、手、策略及场景模板 |

`objects.py` 管物体及识别网格；`models.py` 管模型装配；`joints.py` 管关节顺序；`transforms.py`、`poses.py` 管变换与抓姿；`configuration.py`、`paths.py` 管配置和路径。

## 共享与差异

- 两端使用 `tasks/grasp/GraspTask`、`planning.motion.TaskMotion` 和同一任务 profile。观察、选姿、接近、下降、闭手、试提、抬升和重试只维护一处。
- 仿真适配器继承共同任务，增加场景采样和物理评估；真机 `task_adapter.py` 将实测快照变成 TaskState，再把关节目标转换为硬件单位。
- 当前新流程使用 `UpperBodyArmIK`。仿真可配置腰部；当前真机由 `tuning.yaml` 的 `controller.ik.allow_waist=true` 启用腰 yaw，与右臂七关节共同求解。关节空间与任务空间插补均由共同运动层实现。
- 真机按初始实测关节和重力方向建立 `task_ground`：右踝水平投影为原点、脚底为 Z=0。依赖右脚保持支撑且不滑动，不代表检测了足底接触。
- 真机任务/IK 在单 worker 中执行，身体发送环路保持独立。取消会更新 generation，旧结果不能下发。
- 几何检查及绕行仍由共同任务实现；仿真保留物块 3 mm 检查和 RRT-Connect。真机测试由适配器关闭 `geometry_checks_enabled`、两项执行间隙及物块重规划，跳过路径/手指接触限制。两端继续使用同一 IK 与任务阶段实现。
- `contact_and_lift` 用接触与物体跟随验证成功；真机当前为 `attempt_only`，只到 `HOLD_UNVERIFIED`，不报告抓牢。缺失测量不能用模型真值补造。

## 参数归属

真机微调独立在 `realworld/grasp/tuning.yaml`，仅真机加载，见[真机抓取调参](grasp_tuning.md)。仿真保持原有 profile、`shared/arm_ik.yaml`、`task/` 和参考姿态 YAML，不受真机微调影响；两端共用任务和IK实现。真机硬件、标定及网络在 `realworld/grasp/config.yaml`，由 `tuning_file` 指向微调文件。
物体尺寸只改 `assets/objects/`；`outputs/` 是输出和历史数据，不作为另一套源码。

[仿真启动](simulation.md) · [真机启动](../realworld/README.md) · [配置字段](../config/README.md)

## 骨盆坐标下的视觉与 IK

FoundationPose 原始话题仍为相机光学坐标。真机按图像时刻的实测关节，通过 `T_pelvis_hand @ T_hand_optical @ T_optical_object` 直接计算骨盆下的物体位姿，日志标记 `frame=pelvis`。骨盆原点为 pelvis link，轴沿模型骨盆坐标轴，单位米，四元数 wxyz；此时 Z 不再是离地高度。

真机与仿真的共同 `UpperBodyArmIK` 将目标转换到骨盆下，并以同一坐标系计算位置误差、旋转误差和雅可比。腿和浮动基座不参与求解；腰部是否参与仍由原有配置决定。`task_ground` 仅保留为场景、地面高度及固定物体的表示，图像时刻的骨盆位姿由适配器用于场景映射，不作为 IK 的求解坐标系。右脚固定仍是该地面表示的假设。启动日志显示 `ik_frame=pelvis; vision_frame=pelvis`。

`DESCEND` 按实测 `grasp_site` 与抓取目标的位置距离判断：误差 ≤1 cm 立即进入 `CLOSE`；否则下降阶段累计满5 s也进入 `CLOSE`。不再以2.5 s最短等待、姿态误差、关节跟踪误差或速度作为闭手切换条件。参数为 `task.descent_close_position_tolerance=0.01`、`task.descent_close_timeout=5.0`，由真机与仿真共同任务使用；IK与指令层的限位、限速及数值检查继续保留。

操作员结束抓取的收尾阶段统一实现在共同 `GraspExecutionMixin`：松手 → 观察关节位 → 放下右臂。真机接口仅取消旧异步 generation、提交 `finish_requested` 快照并接收共同任务命令；桥接和身体停止服务不改动。

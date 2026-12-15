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
- 当前新流程使用 `UpperBodyArmIK`。仿真可配置腰部；当前真机由所选任务的 `tuning.yaml` 的 `controller.ik.allow_waist=true` 启用腰 yaw，与右臂七关节共同求解。关节空间与任务空间插补均由共同运动层实现。
- 真机按初始实测关节和重力方向建立 `task_ground`：右踝水平投影为原点、脚底为 Z=0。依赖右脚保持支撑且不滑动，不代表检测了足底接触。
- 真机任务/IK 在单 worker 中执行，身体发送环路保持独立。取消会更新 generation，旧结果不能下发。
- 几何检查及绕行仍由共同任务实现；仿真保留物块 3 mm 检查和 RRT-Connect。真机测试由适配器关闭 `geometry_checks_enabled`、两项执行间隙及物块重规划，跳过路径/手指接触限制。两端继续使用同一 IK 与任务阶段实现。
- `contact_and_lift` 用接触与物体跟随验证成功；真机当前为 `attempt_only`，只到 `HOLD_UNVERIFIED`，不报告抓牢。缺失测量不能用模型真值补造。

## 参数归属

真机以 `realworld/grasp/tasks/<任务>/task.yaml` 选择基础 profile、物体及 `tuning.yaml`，再叠加任务内 `tuning_taught.yaml`，见[真机抓取调参](../realworld/grasp/tasks/README.md)。仿真保持原有 profile、`shared/arm_ik.yaml`、`task/` 和参考姿态配置，不加载真机任务覆盖；两端共用任务和 IK。
物体尺寸只改 `assets/objects/`；`outputs/` 是输出和历史数据，不作为另一套源码。

[仿真启动](simulation.md) · [真机启动](../realworld/README.md) · [配置字段](../config/README.md)

## 真机坐标与阶段

FoundationPose 位姿在相机光学系；真机使用图像时刻实测关节和手眼标定进行转换，并以不滑动的右脚作为 `task_ground` 锚点。共同 `UpperBodyArmIK` 将任务目标转换到骨盆系求解。具体闭手切换、收尾及当前任务参数见[共同抓取状态机](../src/h1_2_wbc/tasks/grasp/README.md)；不要将某次试验的固定数值当成所有任务配置。

# h1_2_wbc：结构与逐文件说明

包分为物理环境、控制器、感知、任务、组合层和交互应用。
根目录只保留包配置、锁文件和文档，不再保留旧入口转发或重复依赖清单。
`scripts/` 放调姿工具，`experiments/` 放实验组装与验收。

## 每个代码文件

以下路径均相对于 `src/h1_2_wbc/`。

| 文件 | 作用 |
| --- | --- |
| `__init__.py` | 定义包版本；不导入可选后端，不创建窗口。 |
| `models.py` | 装配官方身体和左右手；加载浮动整机/桌面场景并生成同模型文件导出。 |
| `paths.py` | 统一包内资产、默认 FTP 抓姿、工作目录、输出目录和场景缓存路径。 |
| `poses.py` | 定义 `SavedGraspPose`，读取 FTP 相对物块抓姿、张手/闭手目标及推荐物块位置；提供偏航和四元数组合。 |
| `transforms.py` | MuJoCo wxyz 四元数、旋转矩阵与 XYZ 欧拉角转换，供手部调姿使用。 |
| `envs/build_robot.py` | 官方 URDF 到分体 MJCF 的可复现转换，保留 link 惯性、关节命名、限位和 mimic。 |
| `envs/hand.py` | `HandEnvironment`：加载左右 Inspire FTP 手场景；管理关节、mimic、接触、单步物理、静态调姿和 JSON 位姿保存/恢复。 |
| `envs/workbench.py` | `WorkbenchEnvironment`：加载完整机器人工作台；推进物理、模拟双稳态开关、采集 RGB-D 和查询手部接触；检测失效的场景资产路径并重建。 |
| `envs/build_workbench.py` | 读取包内机器人和工作台模板；保留浮动骨盆，配置任务相机/工具点及力矩控制，生成场景 XML 和控制配置。 |
| `envs/newton_grasp.py` | 定义 `GraspSceneConfig`、`BlockHandContact` 和 `H12GraspEnv`；创建 Newton FTP 机器人、桌面和动态物块，管理接触、状态缓冲和物理子步。 |
| `controllers/hand_pd.py` | 将独立角度目标转为受官方电机限幅的 PD 力矩。 |
| `controllers/finger_ik.py` | `FingerIK`：暂停时以阻尼最小二乘法拖动所选手指；雅可比包含从动关节耦合，限制调整到该手指链。 |
| `controllers/ik.py` | `MuJoCoRightArmIK` 和 `IKResult`：在独立 MuJoCo 状态中求 FTP 右臂 6D IK，返回关节目标，不改写实时仿真状态。 |
| `controllers/newton_arm.py` | `NewtonArmController`：关节目标插值、阻抗控制、重力补偿、当前状态绑定和力矩限幅；可分别控制双臂。 |
| `controllers/ftp_constants.py` | FTP 双臂关节名、TCP 坐标和确定性 IK 初值；统一实验与预览工具的命名。 |
| `controllers/workbench.py` | `WorkbenchController`：完整 Inspire FTP 机器人的 IK、目标限速、手型设置及关节 PD；`compute_torques()` 返回力矩，由环境执行。 |
| `controllers/workbench_constants.py` | 完整机器人抓取与按压开关所用的目标手掌朝向。 |
| `perception/object_pose.py` | `ObjectPoseEstimate` 与 `GroundTruthObjectPose`：Newton 实验的可替换物体位姿接口；当前显式使用仿真真值。 |
| `perception/wrist.py` | `WristVision`：基于颜色、深度及相机标定定位物块/开关，拟合开关平面并判断视觉 ON/OFF；不读取目标物体真实位姿。 |
| `tasks/hand_grasp.py` | `HandGraspTask`：独立 Inspire FTP 手的闭合、10 cm 抬升及保持；判断物块抬升、跟随误差、承载接触和地面支撑。 |
| `tasks/newton_grasp.py` | `GraspPhase` 与 `NewtonGraspTask`：注入环境、IK、双臂控制器和示教抓姿；规划接近/抬升，控制闭指并通过对向接触门控持物。无 CLI 或显示代码。 |
| `tasks/workbench_grasp.py` | `GraspTask`：完整 Inspire FTP 机器人观察、接近、闭手、测试抬升、保持和放回状态机。此任务的已有持续持物失败尚未修复。 |
| `tasks/wall_switch.py` | `SwitchTask`：视觉定位、对准、接近、按压、撤手和视觉确认；无目标时禁止按压。 |
| `runtime/hand_editor.py` | `GraspEditor`：组合手部环境、手指 IK 和抓取任务；按给定时长步进，提供暂停恢复与调姿会话接口，不创建窗口。 |
| `runtime/workbench.py` | `Workbench`：组合环境、控制器和视觉；连接力矩计算与物理推进，为任务提供移动、手型、相机和接触接口。 |
| `runtime/newton_view.py` | `NewtonSceneView`：绑定 Newton 查看器、相机、外力回调、状态和接触显示，避免物理环境依赖 UI。 |
| `apps/workbench.py` | 完整机器人应用入口：命令行、交互主循环、任务选择、暂停/重置、日志和截图；对应 `h1-workbench`。 |
| `apps/display.py` | 完整机器人总览相机、RGB-D 识别框、任务状态和开关状态叠加。 |

`apps/`、`controllers/`、`envs/`、`perception/`、`runtime/`、`tasks/` 中的
`__init__.py` 只声明 Python 子包，没有隐藏初始化或重复导出逻辑。

## scripts：抓姿调试工具

| 文件 | 作用 |
| --- | --- |
| `scripts/hand_grasp_editor.py` | Inspire 左右手 GLFW 调姿界面：相机、拾取拖动、滑块、DPI 字体、保存加载及无界面回放；底层调用包内 `GraspEditor`。 |
| `scripts/mujoco_pose_tuner.py` | FTP/Tk 通用滑块调姿：调整手和物块自由位姿、手指关节，保存和加载 freejoint 格式 JSON，支持暂停编辑和物理运行。 |
| `scripts/mujoco_grasp_pose_viewer.py` | 把默认示教抓姿变换到整机工作空间，以 6D IK 显示 FTP 右臂目标；属于姿态预览，不执行完整抓取。 |
| `scripts/mujoco_mocap_grasp.py` | 独立 FTP 动态手抓取诊断：mocap 目标通过 weld 驱动真实动态腕部，PD 闭指后抬升；输出接触数和物块抬升结果。 |

两种调姿 JSON 不同：Inspire FTP 编辑器使用 `hand_world/block_world/joints`；
FTP 通用调姿器使用 `freejoints/joints`；Newton 默认示教文件使用相对物体的
`wrist_in_object/finger_targets`。不要把不同格式直接互换。

## experiments：实验与验收

| 文件 | 作用 |
| --- | --- |
| `experiments/__init__.py` | 让仓库内实验支持 `python -m experiments...`；不打入 wheel。 |
| `experiments/newton_grasp.py` | 解析参数、采样物块布局、构造环境和控制器并注入任务；显示阶段与误差指标，调用 Newton 主循环。 |
| `experiments/verify_model.py` | 校验官方 URDF/网格、惯性、关节、mimic、浮动基座、独立 FK 和导出一致性。 |
| `experiments/verify_workbench.py` | 完整机器人验收：开关位置/朝向扰动、真实食指接触、视觉复核、丢失目标保护；也包含现有整机抓取验收和证据截图。 |

包内没有实验入口、验收断言或测试套件。Newton 实验的 `test_final()` 是外部实验
适配 Newton 运行器的结果检查，不是包模块的运行依赖。

## assets：唯一官方机器人

`assets/h1_2/` 包含官方 FTP URDF、88 个网格、`body.xml`、`left_hand.xml`、
`right_hand.xml`、`defaults.xml` 和来源校验记录。身体提供腕部安装 frame，
`models.robot_spec()` 装配双手，独立工具直接加载相同手文件。`scene.xml` 是环境模板。

`assets/hand_grasp/` 保存左右手小物块场景及右手示教诊断场景；`assets/workbench/`
保存墙面开关和传感器模板；`assets/grasp_poses/` 保存任务抓姿及调姿样例。
旧普通 Inspire 和单独编辑的 FTP 整机已移除。Newton/原生查看器使用
`outputs/models/h1_2.xml` 装配缓存，不维护第二套机器人参数。

## 调用关系

完整机器人：`apps.workbench → runtime.Workbench → controller.compute_torques → env.step_physics`。
任务通过 Workbench 下发目标；RGB-D 由环境采集，视觉模块负责识别。

独立调姿：`scripts/hand_grasp_editor → runtime.GraspEditor → HandEnvironment + FingerIK + HandGraspTask`。

Newton：`experiments.newton_grasp → 构造环境/IK/控制器 → NewtonGraspTask.step → env.step_physics`；
`NewtonSceneView` 单独负责显示。环境不反向导入控制器、任务或 UI。

## 路径、安装和输出

`uv sync` 在源码目录安装 editable 包；`uv build` 生成含资产的 wheel 和源码发行包。
两种安装方式都从 `h1_2_wbc/assets/` 读取模型，不再回退查找根目录 `assets/`。
`scripts/`、`experiments/` 随源码发行，不安装进 wheel。

editable 模式默认输出到仓库；wheel 默认输出到调用者工作目录。
可设置 `H1_2_WBC_WORKSPACE` 指定输出根目录。
`outputs/scenes/workbench/` 是生成场景，`outputs/` 存日志和截图，`grasp_poses/`
存用户抓姿。场景记录资产绝对路径，包迁移后自动重建；修改模型内容后手动运行
`h1-build-scene` 重建。程序不写包的安装目录。

## 已清理的旧内容

- 根目录的旧脚本转发和重复 requirements 文件；统一使用 `pyproject.toml` 与 `uv.lock`。
- 只跟踪随机空间位置的旧 Newton 开关演示、对应环境与到达任务；保留真实开关操作。
- 历史 CSV 结果和重复实验转发入口。
- 未接入的 FoundationPose/DexGraspNet 第三方源码及抛出 NotImplementedError 的占位适配器。
- 已完成使命的一次性模型拆分脚本，以及历史简化模型和未引用网格。

这些清理没有改变当前抓取的增益、碰撞参数或成功判据。

## 浮动基座与控制范围

原模型、文件导出、桌面场景、工作台及 Newton 环境均保留 `floating_base_joint`。
Newton 为它保留六个未驱动 DoF，PD 用真实 DoF 偏移映射，而非按 joint 序号索引。
手部从动关节不添加独立位置驱动。工作台逐刚体重力补偿仅用于操作调试，骨盆未
固定到世界；当前没有站立/全身平衡策略，之前固定基座的任务结果不能直接沿用。

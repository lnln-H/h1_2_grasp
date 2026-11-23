# 结构与代码职责

```text
config/                     Hydra 运行配置与分组
src/h1_2_wbc/
  assets/h1_2/              唯一官方机器人，身体/双手分体 XML
  assets/scenes/            独立的 grasp/switch 场景 XML、公共环境、手部传感器
  assets/hand_grasp/        独立手调姿场景
  configuration.py         配置组合、路径解析和时序校验
  models.py                机器人装配、精确 XML 导出与资源指纹
  joints.py                身体与手部主动关节分组
  envs/                    XML 场景装配、Newton 物理环境、独立手环境
  controllers/             环境关节 PD 追踪、独立手 PD 与耦合手指 IK
  perception/              腕部 RGB-D 物块/开关定位
  tasks/                   抓取、开关、独立手任务状态机及运动目标生成
  runtime/                 整机仿真循环与独立手调姿运行时
  apps/                    Hydra 应用入口和显示
scripts/                    独立手交互工具
experiments/                grasp/switch 的 Hydra 启动入口
```

## 仓库目录与运行产物

| 目录 | 用途 | 清理时注意 |
| --- | --- | --- |
| `experiments/` | 抓取与开关仿真启动入口 | 状态机在 `src/h1_2_wbc/tasks/` |
| `deployment/calibration/` | 真机标定采集、反馈 FK/TF 和 ROS launch | 不发布运动命令 |
| `scripts/calibration/` | 离线标定、模型外参校验和点位生成 | 共用 `perception/hand_eye.py` 算法 |
| `src/h1_2_wbc/` | 仿真、控制、感知、ROS wrapper 和模型资源 | 运行必需，勿按文件类型批量删除 |
| `config/` | Hydra 场景、控制器、感知和任务参数 | 运行必需 |
| `grasp_poses/` | 抓取姿态模板 | 与物块尺寸对应，需保留 |
| `assets/foundationpose/` | FoundationPose 的物块模型 | mesh 尺寸须与仿真物体一致 |
| `scripts/` | 安装、编辑、对照图与结果分析工具 | 按入口引用判断是否使用 |
| `docs/` | 操作、架构与实验说明 | 实验结果的解释和复现条件 |
| `outputs/` | 试验结果、视频、图像和遥测 | 用户数据；不作为可随意删除的缓存 |
| `.pixi/` | 本项目的 ROS/Python 环境 | 当前 ROS 运行依赖；勿直接删除 |
| `ros_ws/install/` | Newton 侧构建好的 ROS 消息 | 运行时需要 source，勿只因它是生成物删除 |
| `ros_ws/build/` | ROS 消息构建中间产物 | 可重建，但保留可避免重建成本 |
| `ros_ws/log/` | colcon 构建日志 | 可再生成；与实验记录不同 |
| `dist/` | 旧 Python 发布包 | 可以重建，但仍可能是用户留存的构建成果 |

## 每个代码文件

包内路径相对于 `src/h1_2_wbc/`。

| 文件 | 职责 |
| --- | --- |
| `__init__.py` | 包版本；不启动窗口或导入可选后端。 |
| `configuration.py` | 从源码 `config/` 或 wheel 内相同配置组合 Hydra；解析资产路径，校验物理/控制频率整除关系。 |
| `joints.py` | 按 XML 顺序统一划分身体和手部主动关节，供环境、控制器和场景构建共享。 |
| `models.py` | 装配身体和双手；精确保留源 XML 数字，生成整机缓存；提供模型加载与指纹。 |
| `paths.py` | 只读资产、源码目录和可写工作目录/输出目录。 |
| `poses.py` | 保留历史相对物体示教 JSON 的读取与四元数工具；新场景不默认加载历史示教。 |
| `transforms.py` | MuJoCo wxyz 四元数、旋转矩阵和欧拉角转换。 |
| `envs/build_robot.py` | 官方 URDF 到身体/左右手 MJCF 的可复现转换；Hydra `model.yaml` 指定输入输出。 |
| `envs/build_scene.py` | 读取机器人和独立场景 XML，挂载传感器，应用运行参数，生成并校验场景；不创建程序化几何。对应 `h1-build-scene`。 |
| `envs/workbench.py` | Gymnasium 环境：分步骤建立求解器、关节映射、执行器和空间；接收身体和手部关节目标，使用配置的 PD 增益计算限速后的力矩，推进 Newton 物理，返回观测和接触；管理相机和重置。 |
| `envs/interaction.py` | 环境状态快照的数据结构；任务不访问仿真器内部状态。 |
| `envs/hand.py` | 独立左右手模型、mimic、静态调姿、接触及 v3 JSON 保存/加载。 |
| `envs/render_geometry.py` | 为 ViewerGL 标记任务场景可见几何及可配置地面颜色，不修改碰撞行为。 |
| `controllers/lower_body_policy.py` | 组装站立或走动观测并执行腿部策略。 |
| `perception/pose_tracker.py` | 发布带时间戳的腕部 RGB-D，读取并转换可信 ROS 位姿，管理跟踪重置。 |
| `controllers/joint_pd.py` | 环境内关节目标限速与 PD 追踪，每物理子步计算受限力矩。 |
| `kinematics/ik.py` | 使用 MuJoCo 雅可比转置从当前状态计算一步右臂关节增量，零空间优化肩部和肘部姿态。 |
| `tasks/motion.py` | 任务侧关节目标和手型生成；组合独立 IK 求解器并从状态快照生成目标，不计算物理力矩。 |
| `controllers/hand_pd.py` | 独立手角度目标到限幅 PD 力矩。 |
| `controllers/finger_ik.py` | 暂停时用耦合雅可比拖拽指节，计入从动关节传动关系。 |
| `perception/wrist.py` | 从 RGB-D 颜色和深度定位物块、拟合开关平面、识别摇臂状态；不使用目标真实位姿定位。 |
| `tasks/hand_grasp.py` | 独立手闭指/抬升/保持；检查抬升、相对跟随、承载力及地面支撑。 |
| `runtime/workbench.py` | 整机任务创建、多试验仿真循环、结果和遥测。每次试验结束（成功、失败或超时）后记录结果并重置环境开始下一次，共 `run.episodes` 次；`_run_finished()` 是唯一的结束判断，`run.seconds` 限制单次试验而非整个运行。每轮调用 viewer 的 `render()`。 |
| `runtime/hand_editor.py` | 组合独立手环境、手指 IK、50 Hz 目标更新、500 Hz PD 和抓取状态机。 |
| `apps/workbench.py` | 简短的实验入口：创建仿真、初始化任务并执行。 |
| `apps/workbench_viewer.py` | 从 Hydra 配置创建 ViewerGL，处理按键、面板、相机与接触显示，并通过回调请求任务操作；无窗口模式提供相同接口的空 viewer。 |
| `apps/workbench_recorder.py` | 按需使用无窗口 ViewerGL 录制视频、保存阶段截图和最终帧；不启用时不创建渲染器。按试验分段：第一次用 `video.mp4`/`final.png`/`frames/`，之后为 `episode_00N_*`，不把多次试验连成一条视频。试验结束才调用 `end_episode()`；窗口中途关闭时 `close()` 只把已录到的帧写出，该次试验不会被计入 `episodes.json`。 |
| `apps/hand_viewer.py` | 手部 ViewerGL、手掌/手指射线拾取、鼠标拖拽和 ImGui 调姿面板；显示状态从独立手 MuJoCo 状态同步。 |
| `apps/contact_visualization.py` | 原生 MuJoCo CPU 接触点/力显示；MuJoCo-Warp 和其他 Newton 后端可使用 Newton Contacts 与力观测接口。 |
| `apps/display.py` | 腕部 RGB-D 识别结果叠加。 |

各子包的 `__init__.py` 仅声明 Python 包，无隐藏初始化。整机任务通过 `run_experiment(config, task_factory)` 接入共享运行器；工厂接收机器人模型、元数据和配置；任务自行管理运动学、初始化和目标生成，通过 `act(state)` 返回动作，重置时重新创建。

抓取通过 `python -m experiments.newton_grasp` 启动，控制逻辑位于 `src/h1_2_wbc/tasks/grasp/`。开关任务通过 `python -m experiments.newton_switch` 启动。

| 包外代码 | 职责 |
| --- | --- |
| `scripts/hand_grasp_editor.py` | Hydra `editor.yaml` 入口，负责左右手、位姿加载和无界面运行，并启动 ViewerGL 调姿窗口。 |
| `experiments/newton_grasp.py` | Hydra 配置和抓取入口。 |
| `tasks/grasp/task.py` | 初始化、重置、每步控制调度和结果记录。以下 `tasks/` 路径均位于 `src/h1_2_wbc/`。 |
| `tasks/grasp/vision.py` | 腕部相机观察、FoundationPose 位姿接收、回到抓取起始姿态。 |
| `tasks/grasp/templates.py`、`selection.py` | 加载手部模板、生成候选姿态，排序并选择通过检查的候选。 |
| `tasks/grasp/planning.py`、`clearance.py` | 求解及复核关节路径、检查执行中的桌面和物块间隙。 |
| `tasks/grasp/execution.py` | 进手、闭手、试提、重新观察、抬升与保持。 |
| `experiments/newton_switch.py` | 开关仿真的 Hydra 配置入口，设置初始开关角度并启动运行器。 |
| `tasks/switch.py` | `SwitchTask` 状态机：观察、对准、按压、撤回和状态复核，以及食指接触判据。 |
| `experiments/launch.py` | `h1-workbench` 兼容入口，根据配置选择并启动对应实验。 |
| `experiments/__init__.py` | 允许以 `python -m experiments...` 启动。 |

## 物理、控制与观测

`Hydra → build_scene(XML) → Newton ModelBuilder.add_mjcf → SolverMuJoCo`。
机器人/场景几何只来自 XML；ModelBuilder 不手动创建物体。

每 20 ms：任务读取环境状态并发送关节目标位置；环境在 10 个 2 ms 物理子步中
分别计算 PD 力矩并叠加每控制周期更新的双臂重力前馈。开关的双稳态被动力矩每物理步更新。手指从动关节通过 equality
传动，没有独立电机；启用浮动时六自由度基座没有电机或固定约束；关闭浮动时仅移除生成场景的骨盆 freejoint。

Newton 导入后可能改变名称和内部顺序。环境按源关节名建立映射，保留一份源
`MjModel/MjData` 用于 IK、FK 和相机。该镜像只做 `mj_forward`，从不 `mj_step`。
真正动力学只由 Newton 的 `SolverMuJoCo.step` 推进，控制通过
`control.mujoco.ctrl` 按 XML 电机顺序传入。碰撞和接触力取自实际求解器，
再映射回官方身体名称。CPU 后端保留自身双精度状态和 warm start，避免每子步
重新导入 Newton 单精度 FK。重置时才将准备好的状态发布给后端。

整机窗口通过 Newton ViewerGL 直接显示 Newton `State`；鼠标拾取产生的外力在每个
物理子步传给 Newton。手部工具保留原生 MuJoCo 物理，将刚体位姿同步到 ViewerGL
显示模型；拖拽拾取用 MuJoCo 射线查询，指节调整仍走耦合 IK。腕部 RGB-D 是任务
感知输入，由 MuJoCo 离屏传感器生成；可选图像窗口由 ViewerGL 显示。两个 OpenGL
上下文在采集和显示时显式切换。

接触可视化读取求解器真正使用的接触：MuJoCo CPU 直接读取 `MjData.contact` 和
`mj_contactForce`，按 ViewerGL 的 Show Contacts/Normal/Contact Mode/Force 开关
绘制；黄色点不表示接触模式分类。Newton 1.7 的 CPU `update_contacts()` 不支持接触
导出，因此不依赖它，也不运行另一套碰撞检测。MuJoCo-Warp 使用设备上的 Newton
`Contacts` 与 ViewerGL 原生 `log_contacts()`，支持传入力观测。`solver_contact_display()`
按 MuJoCo CPU / MuJoCo-Warp 自动选择数据来源；已有 Newton `Contacts` 和新版力观测
的调用方可通过 `contacts=`、`observables=` 传入同一组缓冲。未提供力观测时，Newton
1.7 的 MuJoCo-Warp 导出使用其兼容接口填充接触力。当前整机环境仍限于 MuJoCo CPU；
Warp 接口已在 CPU 上运行验证，尚未在 CUDA 设备上实测。

XML 保留碰撞掩码：默认机器人内部不碰撞，任务物体仍能与手、桌面、地面或开关
接触。不能对整个导入场景关闭 self collisions，否则物块与桌面也可能被过滤。

物理参数/控制器/任务/感知/界面均从 [Hydra 配置](../config/README.md) 读取。
环境检查实际后端 friction、condim、solref、solimp、margin、gap、impratio 和 mimic
数量，避免导入参数漂移。验收还比较质量、惯量和关节 damping/armature/frictionloss。
Newton 会将极小但有效的传感器框架惯量加上约 1e-6；由于源 XML 已由 MuJoCo 校验，
环境在创建求解器前恢复原始张量，保持官方参数。默认 500 Hz 物理、50 Hz 控制/显示。

## 资产、输出和安装

身体和双手来自同一官方模型；`assets/scenes/grasp.xml` 与 `switch.xml` 分别定义
环境，`common.xml` 定义公共地面/灯光，`hand_sensors.xml` 定义附件位置；
`grasp_object.xml` 是整机和左右手调姿场景共用的物块定义。
整机抓取物块为 7.5×16×7 cm、0.1 kg；默认加载右手编辑器保存的相对抓姿，
不存在兼容姿态时提示先保存抓姿，默认使用仿真真值定位。
任务的 `reset_options(rng)` 按配置采样物块位置和 yaw，再由环境应用。抓姿预检会检查
保存模板的对称分支、腕部转角、IK 和整手路径净空。视觉定位与站位流程见
[FoundationPose 运行手册](simulation.md)。

生成场景位于 `outputs/<task>/scene/scene.xml`，每次从 XML 和配置重新生成。
同目录上级保存 `config.yaml`、`last_run.json`、`telemetry.csv` 和 Hydra 覆盖记录；
`run.episodes>1` 时另有 `episodes.json` 保存每次试验的结果，`last_run.json` 追加汇总字段。
每个并行实验应覆盖 `run.output_dir`，避免写入同一输出目录。

wheel 包含包代码、资产、相同的 Hydra 配置、两个实验任务及兼容入口；不包含两个 verify 验收脚本。源码发行包含完整实验、工具和文档。
输出写入工作目录，可用 `H1_2_WBC_WORKSPACE` 覆盖；不会写入安装目录。

## 控制范围与验证边界

站立策略入口是 `config/standing_grasp.yaml`。环境的 `_configure_standing()`
创建 `controllers/lower_body_policy.py` 中的 `LowerBodyPolicy`，默认加载
`assets/standing/policy.onnx`（`h1_2_policy_8287_nominal`）。每个控制步由
`_standing_target()` 组装 IMU、关节历史、速度指令与上半身跟踪信号，
适配器执行 339 维输入/12 维输出推理，将腿部目标送入 PD 跟踪器。
腿部默认角和增益从 ONNX 元数据读取；右臂仍由任务 IK 控制，手指由抓取状态机控制。
模型来源、观测分段和动作缩放见 `assets/standing/README.md`。

默认固定骨盆。`standing_grasp` 启用浮动基座和 50 Hz 下肢策略。整机保持重力开启，
对配置中的双臂电机添加重力前馈。抓取对照实验应记录初始采样范围、试验次数和各阶段结果。
开关任务需要在当前控制参数下单独验证，基础环境验收不代表任务成功。
旧程序化 Newton 环境、重复右臂控制器、旧直接 MuJoCo 工作台构建器及其 JSON
参数已删除，两项任务共享同一物理入口和 Hydra 配置。

## 真机部署与 bridge 边界

真机入口在 `deployment/grasp/real_grasp.py`，通过同目录 `run.sh` 启动。
项目可视化在 `visualization/`；相机和 ROS 环境脚本在 `deployment/`。
`../sairol_ws/src/humanoid_bridge` 仅保留原始 bridge。CRC 修复保存在
`deployment/bridge/overrides/`，构建时应用到 `outputs/bridge_ws/` 的独立副本，
编译输出也只写入该副本。独立测试文件已移除，运行时状态、限位和命令检查仍保留。

## 共同架构与依赖方向

```text
experiments（配置与启动） → runtime（仿真循环） → tasks（动作阶段）
                                      ↕              ↓
                                  envs（物理）  motion / IK / perception

deployment（真机状态与ROS接口） → 共享 joints / transforms / IK / perception
                               → 原始 bridge
visualization（只读显示） ← ROS状态、图像、目标、TF 或 JSONL
```

模型与场景描述几何和动力学；任务决定何时观察、接近、闭手、按压和退出；
控制器把目标变为 PD 力矩或策略动作；运行器管理步进、显示和输出。
任务接收 `WorkbenchState` 快照，通过 `act(state)` 返回目标，不自行推进物理时间。
真机入口读取实测状态并下发命令，不调用仿真运行循环。

共享实现的位置：

- `joints.py`：27 个身体关节顺序、motor 索引和右臂关节名；标定、控制和候选选择共用。
- `transforms.py`：有限向量验证、齐次变换及四元数工具；调用端的单位和范围检查继续保留。
- `perception/hand_eye.py`：棋盘格几何、图像生成和标定算法；命令行工具只负责输入输出。
- `tasks/base.py`：初始化目标、任务失败和不可达动作处理；抓取与开关继承相同实现。

可视化保持独立的 `h1_2_viewer` 包：ROS 适配转换消息，模型管理 URDF，renderer
负责显示，Blueprint 负责布局。空间数据接口见
[查看器接口](../visualization/docs/INTERFACES.md)。
查看器不发运动命令，不改变控制器状态；可视化卡顿和关闭不构成停控。

新增任务时实现 `WorkbenchTask`、增加配置，并用薄入口传入运行器。
修改模型、步长、关节顺序或坐标约定时，应检查受影响的数据链和结果。
运行产物写入 `outputs/`，不覆盖资产和配置；站立与固定基座的运行结果分别记录。

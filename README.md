# h1_2_wbc

Unitree H1-2 + Inspire FTP Hand 的模型、调姿工具与抓取/开关实验。
机器人以官方 [h1_2_with_FTP_hand.urdf](https://github.com/unitreerobotics/unitree_ros/blob/c0b722ba32084e2d75305014fdcc33b1d907ec4a/robots/h1_2_description/h1_2_with_FTP_hand.urdf)
为基准，身体和左右手分别保存为 XML，保留浮动基座。

给学生的架构教程：[机器人仿真项目的架构与设计原则](docs/simulation_architecture.md)，解释各模块如何协作、为什么这样分层，以及如何继续开发任务和仿真。

## 三个开发板块

按“**环境、仿真、控制器**”阅读和维护代码，具体路径见 [三个板块索引](docs/three_blocks.md)。保留当前共享包、Hydra 配置和 Gym 接口，开关策略继续在 `experiments/newton_switch.py` 中开发。

## 开关任务开发（2026-11-15）

已按最新共享架构适配开关任务，开发入口为 `experiments/newton_switch.py`。阅读 [开关开发约定](docs/switch_framework_plan.md) 和 [本次验收记录](docs/switch_validation.md)。安装依赖后可直接打开 `开关控制.code-workspace`，在 VS Code 选择“开启墙面开关”或“关闭墙面开关”后按 F5。

默认 `task.position_source=sim`，读取仿真真实位姿，不依赖 ROS 2 或 FoundationPose。图形窗口定位后等待 **B 开灯 / N 关灯**，伸出食指实际按压；完成后保持状态，可连续下达下一条指令，无需 R。开关在 **8×8 cm** 区域内随机初始化，仅启动或主动 R 重置时采样。设置 `task.position_source=vision` 可切回腕部 RGB-D 定位。肩肘使用 35、腕部 14 的 PD 刚度与重力前馈。`experiments.verify_switch` 验证开启、关闭、偏移面板及目标不可见时禁止按压。Linux Wayland 图形运行需在进程启动前设置 `PYGLFW_LIBRARY_VARIANT=x11`（VS Code 配置已设置）。
按用途查阅 [docs 文档索引](docs/README.md)。

## 安装与运行

本项目有两种相互独立的运行方式：下面的 `uv` 命令用于普通 Newton 环境；
FoundationPose + ROS 2 的双环境运行请使用
[日常运行命令](docs/run_standing_grasp.txt)或[FoundationPose/ROS 运行手册](docs/foundationpose_newton.md)。不要在 ROS Pixi
环境 `.pixi/envs/default` 上运行没有 `--inexact` 的 `uv sync`：它可能移除
Conda 安装的 ROS 包。仓库目录和生成文件说明见
[项目目录与代码职责](docs/architecture.md)。

```bash
uv sync --python 3.12 --extra newton --extra vision

# 无界面运行；task 自动选择对应 XML 场景
uv run python -m experiments.newton_grasp run.headless=true
uv run python -m experiments.newton_switch run.headless=true run.render_sensors=true
uv run h1-workbench task=switch task.desired_on=false run.headless=true run.render_sensors=true

# Newton ViewerGL 窗口（macOS、Linux、Windows 均使用普通 Python）
uv run python -m experiments.newton_grasp
uv run python -m experiments.newton_switch
# 用标定腕部 RGB-D 估计物块 XYZ + yaw（默认仍用仿真物块位姿）
uv run python -m experiments.newton_grasp task.initialize_at_target_source=vision run.render_sensors=true
# 使用 DFvision Q12-200-15 棋盘格进行手眼标定仿真
uv run --extra vision python -m experiments.hand_eye simulate --output outputs/hand_eye_q12
# 核对模型 XML 和配置中的手眼外参
uv run python -m experiments.calibrate_hand_eye run.headless=true
# 启动时显示实际接触
uv run python -m experiments.newton_grasp run.show_contacts=true
```

DFvision Q12-200-15 棋盘格的参数、角点检查、实机采集和外参部署见[手眼标定操作手册](docs/hand_eye.md)。

右臂笛卡尔目标支持两种 IK 执行方式。默认先完整求解一次并缓存目标关节构型，之后只做
关节空间插补：

```bash
uv run python -m experiments.newton_grasp controller.ik.method=solve_then_interpolate
```

也可以切换为每个控制周期都从最新实测状态重新计算一个雅可比转置增量：

```bash
uv run python -m experiments.newton_grasp controller.ik.method=incremental
```

两种方式共享关节限位、肘部间隙和单步限幅配置。`solve_then_interpolate` 只在笛卡尔目标
发生变化时重新求解；重复发布完全相同的目标会继续使用缓存解。

### 浮动基座站立抓取

```bash
uv run --extra newton --extra vision --with onnxruntime python -m experiments.newton_grasp \
  --config-name standing_grasp run.seed=7
```

追加 `run.headless=true run.realtime=false run.require_success=true` 可无窗口复现并检查抓取是否成功。
结果写入 `outputs/standing_grasp`。已有 Python 环境可以直接运行相同的模块命令，环境中需要
`onnxruntime`，也可用已有的 `onnx` 参考推理后端。

此配置启用骨盆自由关节，以 50 Hz 向 `h1_2_policy_8287_nominal` 策略输入躯干 IMU、双腿和腰部关节状态。
策略观测为 339 维，包括站立/走动模式、上一动作、上半身跟踪信号与相位。当前站立配置关闭自动调整站位，使用零速度指令；显式启用 `task.base_reposition.enabled=true` 后才会根据站位误差生成速度指令。
ONNX 只控制 12 个腿关节，增量 IK 根据实测基座位姿更新右臂目标，原抓取状态机负责闭手和抬升。
每次重置恢复策略的默认腿部姿态并清空观测历史。默认加载本项目内的 `src/h1_2_wbc/assets/standing/policy.onnx`，
这是 `h1_2_policy_8287_nominal` 从 `model_8287` 导出的权重，运行时只需本项目内的副本。
可通过 `controller.standing.model_path` 指定同一 339 维观测接口的 ONNX 权重。

#### 固定下半身的 FoundationPose 抓取

日常入口使用 `--config-name fixed_grasp_foundationpose`。cuRobo 优先规划，
全部候选不通过时，同一份视觉观测交给 MuJoCo IK。站立实验使用
`--config-name standing_grasp`。环境启动、批量运行和结果说明见
[运行手册](docs/run_standing_grasp.txt)。

如果使用已有 Conda 环境，必须用将要运行程序的同一个 Python 安装项目；不同
虚拟环境的包互不共享。推荐 editable 安装，这样修改 `src/` 后立即生效：

```bash
cd /home/lnln/sim/newton_h1_2_scene
/home/lnln/miniconda3/envs/Newton/bin/python -m pip install -e '.[newton,vision]'

# 可以使用模块入口，也可以直接执行实验脚本
/home/lnln/miniconda3/envs/Newton/bin/python -m experiments.newton_grasp
/home/lnln/miniconda3/envs/Newton/bin/python experiments/newton_grasp.py
```

抓取任务默认在已验证的桌面可抓取区域内随机初始化物块 XY 位置。每次正常启动都会
重新采样；指定 `run.seed=2` 可复现实验。采样范围由
[config/task/grasp.yaml](config/task/grasp.yaml) 的 `object_xy_region` 控制；设置
`task.randomize_object=false` 可恢复 XML 固定位置。随机化只发生在 reset，抓取过程中
物块始终是受重力和接触作用的动态刚体。默认在中心 `[0.115,-0.29] m`、半宽
`[0.10,0.09] m` 的椭圆内按面积均匀采样。
整张物理桌面超过单只固定右臂的可达范围。

若出现 `ModuleNotFoundError`，先用同一个解释器执行
`python -m pip show h1-2-wbc hydra-core gymnasium`，不要使用另一个环境的裸
`pip`。无窗口服务器应追加 `run.headless=true`。

两个整机环境均由 **Newton `SolverMuJoCo(use_mujoco_cpu=True)`** 推进物理，使用
MuJoCo 自身的碰撞求解。默认 **500 Hz 物理、50 Hz 控制、50 Hz 目标显示频率**；PD 每
20 ms 更新一次关节目标，在每个 2 ms 物理子步重新计算力矩。可视化统一使用 Newton ViewerGL：
空格暂停，R 重置任务，O/C 张手/闭手，中键拖动旋转视角，滚轮缩放。
腕部 RGB-D 图像由 MuJoCo 离屏传感器生成，按需在 ViewerGL 内显示并用于任务感知。
窗口渲染跟不上时，实际运行可能慢于实时；仿真内部的物理与控制步长不变。
窗口尺寸、相机视角和按键可通过 [viewer 配置](config/viewer/default.yaml) 调整，
例如 `viewer.keys.reset=X`、`viewer.width=1000`；`viewer.enabled=false` 关闭窗口。

也可在 ViewerGL 左侧 **Visualization → Show Contacts** 中启用。原生 MuJoCo CPU
后端显示黄色接触点、绿色法向和红色接触力；仅有几何接触而无约束力时不显示力箭头。
`Contact Mode` 控制黄色点，它不区分粘着和滑动；各层可通过 ViewerGL 的选项单独开关。
MuJoCo-Warp 使用 Newton 原生接触显示。接触显示支持两种数据接口，但当前工作台环境
仍只实现 MuJoCo CPU 物理后端；FoundationPose 的 GPU 运行另见 ROS 运行手册。

所有入口使用 Hydra 的 `key=value` 覆盖配置，不再使用旧 argparse 参数：

```bash
uv run h1-workbench task=grasp run.headless=true run.seconds=1
uv run h1-workbench task=switch --cfg job --resolve
uv run h1-build-scene task=switch
uv run python -m experiments.verify_workbench task=grasp
uv run python -m experiments.verify_workbench task=switch
uv run python -m experiments.verify_model
```

[config/](config/README.md) 管理场景路径、频率、碰撞、PD/IK、感知、任务时序、成功判据、
界面和日志。每次运行在 `outputs/grasp/` 或 `outputs/switch/` 保存解析配置、
生成场景 XML、结果及遥测；Hydra 保存参数覆盖记录。
设置 `run.require_success=true` 可将任务未完成/失败作为非零退出状态。

需要反复测同一任务时用 `run.episodes` 指定试验次数，每次试验完成（成功或失败）
或到达 `run.seconds` 时限后都会重置环境、重新采样物块位置并开始下一次：

```bash
uv run python -m experiments.newton_grasp run.headless=true run.episodes=10 run.episode_pause=0.2
```

每次试验的编号、结果、耗时和物理步数保存在 `episodes.json`，`last_run.json` 追加
`episodes_run`、`episodes_succeeded`、`episodes_timed_out`、`success_rate` 等汇总，
`telemetry.csv` 首列为 `episode`。`run.episodes=1`（默认）与单次运行完全一致：不生成
`episodes.json`，退出状态只看这一次试验；多试验时 `run.require_success=true` 仅在所有
试验都失败时返回非零。窗口模式下按 `R` 重跑当前试验，不占用编号；试验之间由
`run.episode_pause` 控制停留时间。

无窗口模式默认不渲染腕部传感器，适合只使用状态的仿真。开关任务依赖 RGB-D，
需要额外设置 `run.render_sensors=true`；关闭传感器时物理仍会运行，但视觉任务无法识别目标。
窗口关闭与离屏渲染是两回事：启用传感器、录制或截图仍需要可用的图形上下文。

录制和截帧按需启用，使用无窗口的 Newton ViewerGL，结果保存在对应的 `run.output_dir`：

```bash
uv run python -m experiments.newton_grasp run.headless=true run.capture.video=true run.capture.final_frame=true run.capture.stage_frames=true
```

输出 `video.mp4`、`final.png` 和 `frames/` 中的阶段截图。可用 `run.capture.fps`、
`run.capture.width`、`run.capture.height` 设置帧率与尺寸，`run.capture.camera=overview`
选择总览视角。`run.snapshot=true` 仍可单独保存腕部相机画面 `wrist.png`。
多次试验时第一次仍用上述名称，之后每次写入 `episode_002_video.mp4`、`episode_002_final.png`
和 `episode_002_frames/`，录像按试验分段而不是连续成一条。

总览视角在 `config/scene/<task>.yaml` 中按场景定义：`viewer_camera_focus`（注视点）、
`viewer_camera_direction`（相机相对注视点的方向）和 `viewer_camera_distance`（距离），
由工作台解析成 `viewer.camera_position` 和 `viewer.camera_lookat` 的绝对值：抓取场景从
右上方俯视桌面，开关场景站在墙前一侧，使机器人、双手和面板同时入画。`viewer/default.yaml`
只保留这两项作为兜底，实际取值来自场景配置，修改物体区域或控制模式时只需调整场景的
取景参数，无需重新标定一组绝对坐标。

Newton ViewerGL 由进程内唯一的 pyglet 事件循环驱动，任何窗口关闭后都会留下全局的退出
标记，之后再创建的离屏查看器会静默渲染出全黑画面。工作台在创建每个查看器前清除该标记，
并在读到空帧时报错而不是写出黑色素材，因此同一进程内先后运行窗口和录制都可靠。

## 强化学习交互接口

`WorkbenchEnvironment` 实现 Gymnasium 的 `reset(seed=..., options=...)` 和
`step(action)`，并提供 `action_space`、`observation_space`。单次 `step` 推进一个
50 Hz 控制周期，即 10 个 500 Hz 物理步。任务控制器读取状态后，发送以下两组数组：

- `joint_position`：身体主动关节目标位置。
- `hand_position`：双手主动关节目标位置。

数组顺序分别由环境的 `robot_joint_names`、`hand_joint_names` 提供，角度单位为弧度。
`reset(options=...)` 接受 `joint_position`（身体关节初始位置）、`object_position`（物块
世界坐标）和 `object_quaternion`（物块朝向，WXYZ 四元数，会自动归一化）；未给出的项
沿用场景 XML 中的初值。
PD 增益由 [config/controller/pd.yaml](config/controller/pd.yaml) 按身体、手臂、手腕和手指配置，
不随动作变化。环境对目标限速，按 `Kp * (目标 - 位置) - Kd * 速度 + 重力前馈` 计算力矩并按电机上限裁剪；
从动关节仍由 XML mimic 约束驱动。观测包括关节位置、速度和场景物体状态；`info["state"]`
还包含时间、接触、力矩和可选相机观测的快照。数组是副本，修改不会改变仿真状态。

```python
from h1_2_wbc.configuration import load_config
from h1_2_wbc.envs.workbench import WorkbenchEnvironment

env = WorkbenchEnvironment(load_config(["run.headless=true"]))
obs, info = env.reset(seed=0)
action = {
    "joint_position": obs["joint_position"].copy(),
    "hand_position": obs["hand_position"].copy(),
}
obs, reward, terminated, truncated, info = env.step(action)
env.close()
```

基础环境不定义具体任务的奖励或结束条件：它返回零奖励且不会自行终止或截断。
强化学习训练需要在外层任务 wrapper 中定义奖励、成功/失败终止和时间截断；当前
动作空间使用物理单位且未归一化，训练时可按算法需要包装和归一化。
抓取和开关的现有状态机分别在实验脚本中，它们只接收状态快照、生成动作，
不会持有仿真环境。需要图像时由运行器按任务请求获取 RGB-D 与识别结果。

## 场景和机器人

```text
src/h1_2_wbc/assets/
  h1_2/
    h1_2_with_FTP_hand.urdf  # 官方原文件
    body.xml                # 无手身体、27 个主动关节、浮动基座
    left_hand.xml           # 六主动关节、六从动关节及 mimic
    right_hand.xml
    defaults.xml            # 共享关节、接触参数
    meshes/                 # 88 个官方网格和左右腕部 D345I 支架
    source.json             # 固定官方提交及校验值
  scenes/
    common.xml              # 地面、灯光、材质和显示
    grasp_object.xml        # 整机和独立手共用的物块定义
    grasp.xml               # 桌子、7.5×16×7 cm / 0.1 kg 动态物块
    switch.xml              # 墙面、开关面板和活动摇臂
    hand_sensors.xml        # 工具点和指尖 site 的挂载位置
  hand_grasp/               # 独立左右手调姿场景
```

机器人与环境几何全部从 XML 读取。Python 只装配身体/手、挂载传感器、应用 Hydra
参数并调用 Newton；不再通过 ModelBuilder 手工创建桌子和物块。
官方关节范围、质量、惯量和 mimic 保持不变：51 个物理关节加自由基座、39 个主动通道、
12 条 mimic。官方手部模型电机上限为 ±10 N·m；整机场景生成时将右手主动电机上限
覆盖为配置中的 **±15 N·m**，左手仍为 ±10 N·m。

碰撞参数采用独立手编辑器的配置：`condim=4`、`friction=[2.5,0.01,0.001]`、
`solref=[0.004,1]`、`solimp=[0.95,0.99,0.001,0.5,2]`、`impratio=10`。
环境加载时检查 Newton 后端的实际值，避免导入后退回默认参数。

默认 `simulation.robot.floating_base=false`，在生成的任务场景中固定骨盆；
设为 `true` 可启用六自由度浮动基座，官方源模型保持不变。
所有环境使用 `simulation.gravity=[0,0,-9.81]`，所有刚体 `gravcomp=0`。整机控制默认
对双臂施加随姿态变化的重力前馈，可通过 `controller.gravity_compensation.enabled=false` 关闭。
当前没有站立/平衡控制器，浮动机器人不会被人为悬住。

```bash
uv run h1-workbench task=grasp simulation.robot.floating_base=true
```

单独使用机器人模型：

```python
from h1_2_wbc.models import load_robot, robot_xml_path
model = load_robot()
path = robot_xml_path()
```

详见 [模型说明](src/h1_2_wbc/assets/h1_2/README.md) 和 [资产来源](src/h1_2_wbc/assets/ASSET_SOURCE.md)。

## 独立手调姿

```bash
uv run python scripts/hand_grasp_editor.py
uv run python scripts/hand_grasp_editor.py hand=left
uv run python scripts/hand_grasp_editor.py show_contacts=true
uv run python scripts/hand_grasp_editor.py headless=true grasp_test=true pose=/tmp/ftp-right.json
```

拖动手掌/手指或使用滑块；S 保存相对于物块的手和腕部位姿，L 加载，空格开始 PD 闭指、抬升和保持；再次暂停
恢复准备好的位姿。右手新姿态可通过 `task.grasp_pose` 传给整机抓取。独立手测试保持当前拇指 yaw，屈曲目标从当前角度向内增加 0.1 rad。
调姿窗口使用 Newton ViewerGL，独立手物理仍由原生 MuJoCo 推进；它与整机实验共用
手模型、物块定义和碰撞配置；两者的电机力矩限制与控制方式不同。
[交互与姿态格式](docs/hand_grasp.md)。旧尺寸物块的 FTP v3 姿态会自动迁移到新文件，原文件保留；请重新检查接触。

## 当前验证结果

默认整机抓取读取右手编辑器保存的相对抓姿和仿真物块位姿；没有兼容的编辑器姿态时会提示先保存抓姿。
物块在机器人右侧区域内均匀随机初始化。`task.object_xy_region` 默认使用椭圆
`center: [0.115, -0.29]`、
`radii: [0.10, 0.09]`，以排除右臂难以稳定到达的矩形角点，即
x 落在 0.015–0.215 m、y 落在 -0.38–-0.20 m。桌面本身为 x [-0.05, 0.95]、y 半宽 0.4 m，
右肩在 y = -0.148，因此整个区域都在桌面内且在机器人右侧。仍支持 `shape: rectangle`
配 `half_extents`。物块朝向按 `task.randomize_object_yaw=true` 在
`task.object_yaw_range`（默认 `[-π, π]`）内均匀采样，只改变绕竖直轴的 yaw，物块保持直立。
随机仿真在正式重置前会检查四个抓姿候选；没有任何候选同时满足手腕转角、IK、肘部和拇指
路径要求时重新采样位置与 yaw，最多尝试 `task.object_sample_max_attempts` 次。

物块绕竖直轴有 180° 对称，保存的手姿两端都能抓。默认同时读取普通抓姿与立腕抓姿，
把各姿态的两个对称方向都换算成候选；程序先筛选 IK 可达且接近路径中拇指不会提前穿入
物块的方向，再以相对机器人实际初始腕姿（`task.initial_rotation=null` 时从
`controller.initial_arm` 前向计算）的旋转差、腕部移动距离和 IK 误差评分。拇指处于世界
`-Y` 侧仅记录为诊断信息，不是硬性选择条件。
两个对称方向的完整朝向相差
约 70–105°，用完整旋转矩阵比较区分明确；`task.symmetry_angle_deg`（默认 180°）只是
给出候选的生成角度，另一个为它加 180°，不决定最终选哪个。

候选文件由 `task.grasp_poses` 记录；也可以在编辑器保存兼容当前物块的右手抓姿，或通过
`task.grasp_pose` 强制指定单个文件。
通过 `run.seed=1` 可复现，`task.randomize_object=false` 可使用 XML 固定位置。
手指闭合及末端升降采用线性插值；闭合后通过接触与持续抬升判断成功。图形模式默认
在最后一次试验结束或超时后继续保留窗口，直到关闭；可设置 `run.keep_window_open=false`。
已完成的试验会按顺序自动重置进入下一次，窗口不会停在某个完成的试验上。
保存抓姿的抓取路径使用仿真真值，不代表视觉定位抓取；开关任务仍需独立验证。
接近时四指伸开，拇指 yaw 使用候选配置的角度；下降前会采样检查拇指路径。闭合与保持
阶段继续固定该 yaw，只让屈曲关节运动，在抬升不足或接触减弱时逐步增加屈曲预紧。
合并后使用当前编辑器姿态、随机种子 2 的一次无窗口试验成功抬升约 8.5 cm；
这只是单次结果，其他物块位置和朝向仍需验证。

## 代码与发行

[逐文件结构](docs/architecture.md)。后续任务开发主要编辑 `experiments/newton_grasp.py`
和 `experiments/newton_switch.py`，两者各自包含完整的任务状态机和成功判据。
`src/h1_2_wbc/` 提供共享环境、控制器、感知和运行器；`scripts/` 为调姿工具，
`config/` 为 Hydra 配置。`h1-workbench task=...` 由 `experiments/launch.py` 分发到对应实验。

```bash
uv build
```

wheel 包含模型资产、同一套 Hydra 配置和两个实验入口；两个 verify 验收脚本仅随源码发行。
包不会写入安装目录。用 `H1_2_WBC_WORKSPACE` 指定输出根目录。

当前开关点击默认先用仿真真实位姿验证运动与接触，暂不依赖 ROS 2 或 FoundationPose；见 [真值基线说明](docs/switch_sim_pose.md)。设置 `task.position_source=vision` 可恢复腕部视觉定位。

[100 次随机开关测试](docs/switch_100_20261115.md)：仿真真值定位、开灯与关灯各 50 次，100/100 通过，含可复现命令和逐次记录。

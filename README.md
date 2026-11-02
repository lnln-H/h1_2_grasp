# h1_2_wbc

Unitree H1-2 + Inspire FTP Hand 的模型、调姿工具与抓取/开关实验。
机器人以官方 [h1_2_with_FTP_hand.urdf](https://github.com/unitreerobotics/unitree_ros/blob/c0b722ba32084e2d75305014fdcc33b1d907ec4a/robots/h1_2_description/h1_2_with_FTP_hand.urdf)
为基准，身体和左右手分别保存为 XML，保留浮动基座。

给学生的架构教程：[机器人仿真项目的架构与设计原则](docs/simulation_architecture.md)，解释各模块如何协作、为什么这样分层，以及如何继续开发任务和仿真。

## 安装与运行

```bash
uv sync --python 3.12 --extra newton --extra vision

# 无界面运行；task 自动选择对应 XML 场景
uv run python -m experiments.newton_grasp run.headless=true
uv run python -m experiments.newton_switch run.headless=true
uv run h1-workbench task=switch task.desired_on=false run.headless=true

# Newton ViewerGL 窗口（macOS、Linux、Windows 均使用普通 Python）
uv run python -m experiments.newton_grasp
uv run python -m experiments.calibrate_hand_eye run.headless=true
uv run python -m experiments.newton_switch
# 在 ViewerGL 中显示腕部相机图像
uv run python -m experiments.newton_grasp
# 启动时显示实际接触
uv run python -m experiments.newton_grasp run.show_contacts=true
```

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
物块始终是受重力和接触作用的动态刚体。默认在中心 `[0.115,-0.22] m`、半径
`[0.025,0.045] m` 的椭圆内按面积均匀采样，覆盖约 5×9 cm 的固定基座右臂可靠抓取区。
这不是手臂仅能到达的范围，而是当前固定腕姿无需重新规划即可形成稳定力闭合的范围。
整张物理桌面超过单只固定右臂的可达范围。

若出现 `ModuleNotFoundError`，先用同一个解释器执行
`python -m pip show h1-2-wbc hydra-core gymnasium`，不要使用另一个环境的裸
`pip`。无窗口服务器应追加 `run.headless=true`。

两个整机环境均由 **Newton `SolverMuJoCo(use_mujoco_cpu=True)`** 推进物理，使用
MuJoCo 自身的碰撞求解。默认 **500 Hz 物理、50 Hz 控制、50 Hz 目标显示频率**；任务每
20 ms 更新一次关节目标，PD 在每个 2 ms 物理子步按当前状态重新计算。可视化统一使用 Newton ViewerGL：
空格暂停，R 重置任务，O/C 张手/闭手，中键拖动旋转视角，滚轮缩放。
腕部 RGB-D 图像由 MuJoCo 离屏传感器生成，按需在 ViewerGL 内显示并用于任务感知。
窗口渲染跟不上时，实际运行可能慢于实时；仿真内部的物理与控制步长不变。
窗口尺寸、相机视角和按键可通过 [viewer 配置](config/viewer/default.yaml) 调整，
例如 `viewer.keys.reset=X`、`viewer.width=1000`；`viewer.enabled=false` 关闭窗口。
图形模式默认不会因为任务成功、失败或达到 `run.seconds` 而自动关闭；它会继续推进物理
并保持 Viewer，直到手动关闭窗口。无界面运行仍按时限/完成状态自动退出。设置
`run.keep_window_open=false` 才会恢复图形模式自动关窗。

也可在 ViewerGL 左侧 **Visualization → Show Contacts** 中启用。原生 MuJoCo CPU
后端显示黄色接触点、绿色法向和红色接触力；仅有几何接触而无约束力时不显示力箭头。
`Contact Mode` 控制黄色点，它不区分粘着和滑动；各层可通过 ViewerGL 的选项单独开关。
MuJoCo-Warp 使用 Newton 原生接触显示。接触显示支持两种数据接口，但当前工作台环境
仍只实现 MuJoCo CPU 后端；本机无 CUDA，尚未进行 GPU 实机验证。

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

## 强化学习交互接口

`WorkbenchEnvironment` 实现 Gymnasium 的 `reset(seed=..., options=...)` 和
`step(action)`，并提供 `action_space`、`observation_space`。单次 `step` 推进一个
50 Hz 控制周期，即 10 个 500 Hz 物理步。任务控制器读取状态后，发送以下两组数组：

- `joint_position`：身体主动关节目标位置。
- `hand_position`：双手主动关节目标位置。

数组顺序分别由环境的 `robot_joint_names`、`hand_joint_names` 提供，角度单位为弧度。
PD 增益由 [config/controller/pd.yaml](config/controller/pd.yaml) 按身体、手臂、手腕和手指配置，
不随动作变化。环境用速度、加速度和按剩余距离自动减速的梯形轨迹平滑目标，随后按
`Kp * (平滑目标 - 位置) - Kd * 速度` 计算力矩并按电机上限裁剪；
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
    grasp.xml               # 桌子、7.5×16×7 cm / 0.05 kg 动态物块
    switch.xml              # 墙面、开关面板和活动摇臂
    hand_sensors.xml        # 工具点和指尖 site 的挂载位置
  hand_grasp/               # 独立左右手调姿场景
```

机器人与环境几何全部从 XML 读取。Python 只装配身体/手、挂载传感器、应用 Hydra
参数并调用 Newton；不再通过 ModelBuilder 手工创建桌子和物块。
官方关节范围、质量、惯量和 mimic 保持不变：51 个物理关节加自由基座、39 个主动通道、
12 条 mimic。手部电机上限为官方 **±10 N·m**。

碰撞参数采用独立手编辑器的配置：`condim=4`、`friction=[2.5,0.01,0.001]`、
`solref=[0.004,1]`、`solimp=[0.95,0.99,0.001,0.5,2]`、`impratio=10`。
环境加载时检查 Newton 后端的实际值，避免导入后退回默认参数。

默认 `simulation.robot.floating_base=false`，在生成的任务场景中固定骨盆；
设为 `true` 可启用六自由度浮动基座，官方源模型保持不变。
所有环境使用 `simulation.gravity=[0,0,-9.81]`，所有刚体的 MuJoCo `gravcomp=0`。
整机控制器每个控制周期根据当前姿态计算左右臂 `g(q)` 并作为电机重力前馈叠加到 PD；
这不会关闭真实重力，也不会直接给刚体施加悬浮补偿。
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

拖动手掌/手指或使用滑块；S 保存，L 加载，空格开始 PD 闭指、抬升和保持；再次暂停
恢复准备好的位姿。拇指 yaw 保持，屈曲目标从当前角度向内增加 0.1 rad。
调姿窗口使用 Newton ViewerGL，独立手物理仍由原生 MuJoCo 推进；它与整机实验共用
手模型、碰撞配置和 PD 增益。
[交互与姿态格式](docs/hand_grasp.md)。个人文件不会被覆盖。

## 当前验证结果

新后端的时序、XML 参数导入、浮动基座、mimic、物块桌面支撑和重置验收通过。
整机抓取已迁回重构前验证过的 6D 抓姿、左右臂重力前馈、逐关节增益和 500 Hz 子步
PD。机器人先以模型原始关节姿态启动并保持 1 秒，再先向上抬到安全高度、在物块上方
完成横向移动，最后垂直下降到抓取位；不会
把 IK 解写入初始 `qpos`。加入平滑加减速后，多个随机初始位置的 CPU 无界面验收均进入 DONE：
真实对向接触成立；六个主动手指按 4.5 秒同步 smoothstep 闭合，轨迹达到 90% 且夹持稳定后
开始试抬，剩余闭合量由底层限速柔和完成；随后用连续末端轨迹完成
2.5 秒试提和 6 秒正式抬升，两段之间不停车，最终到达 100 mm 末端目标。随机位置测试中
0.05 kg 物块实际抬升约 75--77 mm，并连续保持 3 秒；
`run.require_success=true`
返回 0。程序只在 reset 设置初始位置，抓取过程中没有改写物块位姿或
放宽成功判据。开关环境及短时入口回归通过；完整 ON/OFF 结果仍需分别运行验收。

稳定接触后，手指不再继续追踪完全闭合姿态，而是以实际接触角度加 `0.04 rad` 小预紧
保持物块。检测到实际抬升落后或稳定接触丢失时，每 0.5 秒仅增加 `0.005 rad`，上限
`0.08 rad`。右手采用 `Kp=180`、`Kd=28` 和 `15 N·m` 力矩上限，避免一步跳到大夹紧力
而激发接触振动。抓取建立与试抬阶段要求拇指和至少两个不同手指具有受力接触；保持阶段
则要求物块持续离桌并保有真实对向接触，避免因接触力在相邻指节间切换而产生误判。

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

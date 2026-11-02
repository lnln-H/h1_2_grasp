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
uv run python -m experiments.newton_switch
# 在 ViewerGL 中显示腕部相机图像
uv run python -m experiments.newton_grasp run.camera_window=true
# 启动时显示实际接触
uv run python -m experiments.newton_grasp run.show_contacts=true
```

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
    meshes/                 # 88 个官方网格
    source.json             # 固定官方提交及校验值
  scenes/
    common.xml              # 地面、灯光、材质和显示
    grasp.xml               # 桌子、7.5×16×7 cm / 0.1 kg 动态物块
    switch.xml              # 墙面、开关面板和活动摇臂
    hand_sensors.xml        # 相机和工具点的挂载位置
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

拖动手掌/手指或使用滑块；S 保存，L 加载，空格开始 PD 闭指、抬升和保持；再次暂停
恢复准备好的位姿。拇指 yaw 保持，屈曲目标从当前角度向内增加 0.1 rad。
调姿窗口使用 Newton ViewerGL，独立手物理仍由原生 MuJoCo 推进；它与整机实验共用
手模型和碰撞配置；独立手与整机使用各自配置的 PD 增益。
[交互与姿态格式](docs/hand_grasp.md)。个人文件不会被覆盖。

## 当前验证结果

默认整机抓取使用包内保存的相对抓姿和仿真物块位置，物块在椭圆区域内随机初始化；
通过 `run.seed=1` 可复现，`task.randomize_object=false` 可使用 XML 固定位置。
手指闭合及末端升降采用线性插值；闭合后通过接触与持续抬升判断成功。图形模式默认
在任务结束或超过运行时限后继续运行，直到关闭窗口；可设置 `run.keep_window_open=false`。
保存抓姿的抓取路径使用仿真真值，不代表视觉定位抓取；开关任务仍需独立验证。
在当前 0.1 kg、线性插值配置下，CPU 无界面种子 1–5 均进入 DONE，实际抬升约
74–79 mm；这只是有限样本，不代表整个随机区域均可靠。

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

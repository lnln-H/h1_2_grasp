# h1_2_wbc

Unitree H1-2 + Inspire FTP Hand 的模型、调姿工具与抓取/开关实验。
机器人以官方 [h1_2_with_FTP_hand.urdf](https://github.com/unitreerobotics/unitree_ros/blob/c0b722ba32084e2d75305014fdcc33b1d907ec4a/robots/h1_2_description/h1_2_with_FTP_hand.urdf)
为基准，身体和左右手分别保存为 XML，保留浮动基座。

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
20 ms 计算一次力矩，保持 10 个 2 ms 子步。可视化统一使用 Newton ViewerGL：
空格暂停，R 重置任务，O/C 张手/闭手，中键拖动旋转视角，滚轮缩放。
腕部 RGB-D 图像由 MuJoCo 离屏传感器生成，按需在 ViewerGL 内显示并用于任务感知。
窗口渲染跟不上时，实际运行可能慢于实时；仿真内部的物理与控制步长不变。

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
    grasp.xml               # 桌子、10×5×5 cm / 0.1 kg 动态物块
    switch.xml              # 墙面、开关面板和活动摇臂
    hand_sensors.xml        # 相机和工具点的挂载位置
  hand_grasp/               # 独立左右手调姿场景
```

机器人与环境几何全部从 XML 读取。Python 只装配身体/手、挂载传感器、应用 Hydra
参数并调用 Newton；不再通过 ModelBuilder 手工创建桌子和物块。
官方关节范围、质量、惯量和 mimic 保持不变：51 个物理关节加自由基座、39 个主动通道、
12 条 mimic。手部电机上限为官方 **±10 N·m**。

碰撞参数采用独立手编辑器的配置：`condim=4`、`friction=[2.5,0.01,0.001]`、
`solref=[0.004,1]`、`solimp=[0.95,0.99,0.001,0.5,2]`、`impratio=10`。
环境加载时检查 Newton 后端的实际值，避免导入后退回默认参数。

默认 `simulation.robot.floating_base=true`，保留六自由度基座；设为 `false` 时，
仅在生成的任务场景中移除骨盆 freejoint，将基座固定在初始位姿，官方源模型保持不变。
所有环境使用 `simulation.gravity=[0,0,-9.81]`，所有刚体重力补偿为零。
当前没有站立/平衡控制器，浮动机器人不会被人为悬住。

```bash
uv run h1-workbench task=grasp simulation.robot.floating_base=false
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
此前启用重力补偿时，开关 ON 在 16.58 秒完成，具有真实食指接触和 RGB-D 状态确认。
当前已关闭补偿，这一任务结果不能作为正常重力下的成功结论。
开关 OFF 在对准后丢失腕部视觉目标，尚未通过。
默认整机抓取在闭指后未形成对向接触而失败，当前不能宣称稳定持物；环境重构没有
通过修改物块状态或放宽判据使其成功。抓姿仍需针对新默认小物块调整。

## 代码与发行

[逐文件结构](docs/architecture.md)。`src/h1_2_wbc/` 为包，`scripts/` 为调姿工具，
`experiments/` 为外部实验/验收，`config/` 为 Hydra 配置。

```bash
uv build
```

wheel 包含模型资产和同一套 Hydra 配置；源码发行另含工具与实验。
包不会写入安装目录。用 `H1_2_WBC_WORKSPACE` 指定输出根目录。

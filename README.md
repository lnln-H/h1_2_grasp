# h1_2_wbc

机器人统一为 **Unitree H1-2 + Inspire FTP Hand**，以官方
[h1_2_with_FTP_hand.urdf](https://github.com/unitreerobotics/unitree_ros/blob/c0b722ba32084e2d75305014fdcc33b1d907ec4a/robots/h1_2_description/h1_2_with_FTP_hand.urdf)
为参数基准，保留浮动基座。

## 安装

```bash
uv sync --python 3.12
uv sync --extra newton --extra vision
```

默认依赖为 MuJoCo、NumPy、GLFW；Newton 实验用 `--extra newton`，视觉应用用
`--extra vision`。导入顶层包不打开窗口或初始化 Newton。

## 唯一机器人及模型装配

`src/h1_2_wbc/assets/h1_2/` 包含：

```text
h1_2_with_FTP_hand.urdf  # 官方原文件
body.xml                # 无手身体、27 个关节、浮动基座和腕部安装 frame
left_hand.xml           # 官方 left_* 名称的独立左手
right_hand.xml          # 官方 right_* 名称的独立右手
defaults.xml            # 显式命名的共享动力学和接触参数
meshes/                 # 88 个官方网格
source.json             # 官方提交、URDF/网格校验值及本地选项
scene.xml               # 桌面环境模板，不是另一套机器人
```

```python
from h1_2_wbc.models import load_robot, robot_xml_path, load_table_scene
model = load_robot()        # MjSpec 装配身体和双手
path = robot_xml_path()     # 同模型的文件导出，供 Newton/viewer 使用
scene = load_table_scene()  # 同模型加桌面环境
```

完整模型有 **51 个物理关节 + 浮动基座、39 个主动通道、12 条 mimic 等式**。
官方总质量为 79.5406 kg、躯干为 23.789 kg。躯干碰撞简化为盒体，惯性参数不变。
手部主动电机限幅为官方的 **±10 N·m**。URDF 速度限值保存在 `joint.user[0]`，
MuJoCo 不将该元数据自动作为硬速度约束。

```bash
uv run h1-build-model
uv run mjpython -m mujoco.viewer --mjcf outputs/models/h1_2.xml
uv run python -m experiments.verify_model
```

Linux/Windows 用 `python` 替换 `mjpython`。装配导出位于 `outputs/models/`，
不在 assets 维护另一份整机。来源和转换见 [模型说明](src/h1_2_wbc/assets/h1_2/README.md)。

## 抓姿调试

左右手共用上述手部文件：

```bash
uv run python scripts/hand_grasp_editor.py
uv run python scripts/hand_grasp_editor.py --hand left
uv run python scripts/hand_grasp_editor.py --headless --grasp-test --pose /tmp/ftp-right.json
uv run python scripts/mujoco_mocap_grasp.py --headless
uv run mjpython scripts/mujoco_grasp_pose_viewer.py
uv run python scripts/mujoco_pose_tuner.py
```

依次提供 GLFW 拖拽调姿、独立动态手验证、整机抓姿预览和 Tk 滑块调姿。
Tk 工具需要 Python 的 Tk 支持。六个主动关节可编辑，从动关节按 mimic 更新。
物理 500 Hz、GLFW 界面 50 Hz；角度目标由 PD 转成遵守官方限幅的电机力矩。

GLFW 编辑器默认保存 `grasp_poses/ftp_right.json` / `ftp_left.json`。
新姿态使用带模型标记的 v3 格式；旧普通 Inspire 的 `R_/L_` 姿态不能直接加载，
个人旧文件不会被覆盖。暂停恢复、物块尺寸和格式说明见 [调姿文档](docs/hand_grasp.md)。

## 完整机器人应用与实验

```bash
uv run --extra vision h1-workbench --headless --seconds 1 --no-camera-window
uv run --extra vision mjpython -m h1_2_wbc.apps.workbench
uv run --extra newton python -m experiments.newton_grasp --viewer null --device cpu --num-frames 2
```

模型、工作台和 Newton 环境均保留自由基座，不再删除 freejoint。
工作台保留逐刚体重力补偿用于操作调试，基座能受接触反作用而运动；Newton 使用正常
重力。当前没有站立/平衡控制器，之前固定基座的抓取/开关成功结论不能直接沿用。

工作台按键：B 开、N 关、G 抓取、O/C 张手/闭手、R 重置、空格暂停。
`h1-build-scene` 生成工作台场景；模型或装配代码变化后缓存自动失效。
`experiments/verify_workbench.py` 保留交互验收入口，尚未用于证明浮动基座任务成功率。

## 结构与构建

`src/h1_2_wbc/` 是包；`scripts/` 是调姿工具；`experiments/` 是外部实验及验收。
[逐文件说明](docs/architecture.md)。个人抓姿在 `grasp_poses/`，模型/场景/日志缓存
在 `outputs/`，可通过 `H1_2_WBC_WORKSPACE` 指定输出根目录。

```bash
uv build
```

wheel 包含代码、官方 URDF、分体 MJCF 和网格，不写安装目录；源码发行还包含工具和
实验。详见 [资产来源](src/h1_2_wbc/assets/ASSET_SOURCE.md)。

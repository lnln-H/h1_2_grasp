# h1_2_wbc

H1-2 操作仿真 Python 包：MuJoCo 手部调姿、腕部视觉开关任务，以及 Newton FTP 抓取。
当前整机任务固定骨盆，不包含站立或全身平衡控制器。

## 安装

```bash
uv sync --python 3.12
uv sync --extra newton --extra vision  # 需要全部实验时
```

默认依赖为 MuJoCo、NumPy 和 GLFW。Newton 实验使用 `--extra newton`；
完整机器人视觉任务使用 `--extra vision`。`uv.lock` 锁定版本。
导入 `h1_2_wbc` 不会打开窗口或初始化 Newton。

## 目录

```text
src/h1_2_wbc/       # 可安装、可复用的 Python 包
  assets/          # 机器人、网格、场景模板、默认抓姿
  envs/            # 模型、物理、接触与相机采集
  controllers/     # IK、PD/阻抗、重力补偿和手指控制
  perception/      # 腕部 RGB-D 和仿真真值接口
  tasks/           # 抓取、抬升与开关状态机
  runtime/         # 组合环境、控制器和感知
  apps/            # 完整机器人交互界面
scripts/           # 抓取姿态调试工具
experiments/       # 实验组装和验收，不进入 wheel
docs/              # 操作说明与逐文件架构说明
```

[每个 Python 文件的作用和调用关系](docs/architecture.md)。
资产始终从 `h1_2_wbc.paths.ASSET_DIR` 加载，不依赖启动目录。
个人抓姿位于 `grasp_poses/`，日志和生成场景位于 `outputs/`，均不提交。
设置 `H1_2_WBC_WORKSPACE=/path/to/run` 可改变这些输出的根目录。

## 抓姿调试

Inspire 手的 GLFW 编辑器，暂停时支持手掌拖动、手指 IK 和关节滑块：

```bash
uv run python scripts/hand_grasp_editor.py
uv run python scripts/hand_grasp_editor.py --hand left
uv run python scripts/hand_grasp_editor.py --headless --grasp-test \
  --load grasp_poses/right.json --pose /tmp/right-replay.json
```

空格启动 PD 合拢、抬升和保持；再次暂停恢复准备好的位姿。物理 500 Hz、界面 50 Hz。
完整说明见 [手部调姿文档](docs/hand_grasp.md)。

FTP 手的独立调试工具：

```bash
uv run python scripts/mujoco_mocap_grasp.py --headless
uv run mjpython scripts/mujoco_grasp_pose_viewer.py
uv run python scripts/mujoco_pose_tuner.py
```

分别用于动态抓取验证、整机示教抓姿预览和 Tk 滑块调姿。Tk 工具需要 Python 的
Tk 支持；Linux/Windows 查看器用 `python` 替换 `mjpython`。

## 完整机器人视觉任务

```bash
uv run --extra vision h1-workbench --headless --task switch-on --snapshot
uv run --extra vision h1-workbench --headless --task switch-off
uv run --extra vision python -m experiments.verify_workbench --switch-only
```

交互运行：Linux/Windows 使用 `uv run --extra vision h1-workbench`；macOS 使用：

```bash
uv run --extra vision mjpython -m h1_2_wbc.apps.workbench
```

按键：B 开、N 关、G 抓取、O/C 张手/闭手、R 重置、空格暂停。
场景首次自动生成；资产路径变化会自动重建。修改模型或模板内容后，用
`uv run h1-build-scene` 手动重建。视觉是针对合成开关外观和已知尺寸的基线。

## Newton 抓取实验

```bash
uv run --extra newton python -m experiments.newton_grasp
uv run --extra newton python -m experiments.newton_grasp \
  --viewer null --device cpu --num-frames 1000
```

使用 FTP 模型和包内默认抓姿，执行预抓取、接近、闭合、抬升和保持。
控制周期 50 Hz，默认物理 500 Hz。`--grasp-pose` 可指定自己的 FTP 抓姿文件，
`--randomize-block` 启用物块位置扰动。物体位姿当前来自仿真真值。

独立手抓取回放已验证；完整 Newton 抓取成功率未重新评估。Inspire 完整机器人
抓取的已有持物失败仍保留，没有修改成功判据；开关验收可单独运行。

## 构建

```bash
uv build
```

wheel 含 `h1_2_wbc` 代码及包内资产。源码发行包含 `scripts/` 和 `experiments/`；
它们不安装为包模块。模型来源见 [资产说明](src/h1_2_wbc/assets/ASSET_SOURCE.md)。

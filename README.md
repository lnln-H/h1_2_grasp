# H1-2 manipulation scenes

MuJoCo 手部抓姿编辑、完整机器人腕部视觉操作，以及 Newton FTP 手抓取实验。
可复用实现位于 Python 包 `h1_2_scene`，实验和验收入口位于 `experiments/`。

## 安装

使用 Python 3.12 和 uv。`uv sync` 会创建 `.venv/` 并以 editable 方式安装本项目：

```bash
uv sync --python 3.12
```

按运行入口选择可选依赖：

```bash
uv sync --extra newton             # Newton / Warp 实验
uv sync --extra vision             # MuJoCo 完整机器人、RGB-D 视觉
uv sync --extra newton --extra vision
```

默认依赖只有 MuJoCo、NumPy 和 GLFW。导入包、使用手部编辑器或 MuJoCo IK
不要求安装 Newton、OpenCV 或 CUDA。`uv.lock` 锁定依赖版本。

## 包结构

```text
src/h1_2_scene/
  envs/          # 模型、场景构建、物理步进、接触和传感器采集
  controllers/   # 关节控制、重力补偿、手指 IK、MuJoCo 6D IK
  tasks/         # 闭手/抬升、接触门控、墙面开关任务状态机
  perception/    # RGB-D 基线、仿真真值接口、可选模型适配接口
  runtime/       # 组合环境、控制器与感知；连接查看器与物理环境
  apps/          # GLFW 编辑器、MuJoCo 工作台、显示界面
  poses.py       # 示教抓姿数据结构及读取
  transforms.py  # 坐标变换
  paths.py       # 模型资源与输出路径
experiments/     # 实验组装、随机采样、验收和结果记录；不打入 wheel
tools/           # FTP 抓姿预览、调姿、模型拆分工具
assets/          # Inspire / FTP 机器人模型、环境模板、默认示教抓姿
third_party/     # 分支带入的上游研究项目，未接入默认运行链路
```

环境不导入任务、控制器或查看器；控制器输出命令，任务负责执行顺序和完成条件。
实验负责组装依赖。详细接口和迁移对应关系见 [架构说明](docs/architecture.md)。

## Inspire 手部抓姿编辑器

```bash
uv run h1-hand-editor
uv run h1-hand-editor --hand left
uv run h1-hand-editor --headless --grasp-test --pose /tmp/hand-replay.json
```

暂停时可拖动手掌和手指，或使用滑块调整。空格启动抓取：在当前屈曲关节角上
增加 0.1 rad，拇指 yaw 保持不变，PD 合拢后将腕部目标向上移动 10 cm。
再次暂停会恢复调整好的手、手指及物块位姿。

物理为 500 Hz，界面为 50 Hz。默认自动加载和保存 `grasp_poses/right.json`
或 `left.json`；个人抓姿不提交。回放时可指定独立输出，避免改写原始抓姿：

```bash
uv run h1-hand-editor --headless --grasp-test \
  --load grasp_poses/right.json --pose /tmp/right-replay.json
```

完整操作、PD、碰撞参数、mimic 和保存格式见 [手部工具说明](docs/hand_grasp.md)。
原命令 `uv run python hand_grasp_editor.py` 保留为兼容入口。

## Newton FTP 手抓取实验

已合并 `lnln-version` 中的 `f7ea020`、`9fa03d8` 两个提交。
此实验使用 FTP 白色手，读取 `assets/grasp_poses/right_ftp_table_grasp.json`，
执行预抓取、接近、闭合、抬升与保持，并通过对向接触和物块高度检查结果。
默认启用接触，物块为动态刚体。

```bash
uv run --extra newton python -m experiments.newton_grasp
uv run --extra newton python -m experiments.newton_grasp \
  --viewer null --device cpu --num-frames 1000
uv run --extra newton python -m experiments.newton_grasp \
  --randomize-block --seed 21 --grasp-pose assets/grasp_poses/right_ftp_table_grasp.json
```

默认控制周期 50 Hz，每周期 10 个物理子步，即 500 Hz。`--sim-substeps`
会改变物理频率。场景保留分支的控制增益、接触参数与右手/桌面过滤策略；
这一实验与 Inspire 编辑器使用不同的手模型及控制配置。

当前物体位姿接口使用**仿真真值**。FoundationPose / DexGraspNet 适配器仍是
未实现的可选接口，不能把此入口的结果当作视觉模型推理或泛化抓取成功率。
本次重构验证了短程状态等价，未重新验证 FTP 完整抓取成功率。

墙前随机位置跟踪实验（仅到达，不执行拨动）：

```bash
uv run --extra newton python -m experiments.newton_switch \
  --viewer null --device cpu --metrics-path outputs/switch_tracking.csv
```

根目录 `grasp_experiment.py` 和 `switch_experiment.py` 仅为上述入口的兼容转发。

FTP 独立动态手及调姿工具：

```bash
uv run python tools/mujoco_mocap_grasp.py --headless
uv run mjpython tools/mujoco_grasp_pose_viewer.py
uv run python tools/mujoco_pose_tuner.py
```

调姿工具依赖系统 Tk 支持；个人调姿文件默认保存到 `grasp_poses/ftp_debug_pose.json`。
分支带入的调姿示例位于 `assets/grasp_poses/`，历史跟踪数据位于
`experiments/results/`，这些历史数据不代表本次 FTP 完整抓取性能。

## MuJoCo 完整机器人腕部视觉任务

此入口使用 Inspire 双手，固定骨盆，通过腕部 RGB-D 定位蓝色边框开关，
用食指按压并在撤手后通过视觉确认 ON/OFF。环境与物块没有绑定。

```bash
uv run --extra vision h1-workbench
uv run --extra vision h1-workbench --headless --task switch-on --snapshot
uv run --extra vision h1-workbench --headless --task switch-off
uv run --extra vision python -m experiments.verify_workbench --switch-only
uv run --extra vision python -m experiments.verify_workbench
```

macOS 的交互式工作台使用 `mjpython`：

```bash
uv run --extra vision mjpython -m h1_2_scene.apps.workbench --task switch-on
```

按键：**B** 开、**N** 关、**G** 抓取、**O/C** 张手/闭手、**R** 重置、空格暂停。
GLFW 手部编辑器在 macOS 上仍直接使用普通 Python。

第一次加载会从 `assets/h1_2/h1_2.xml` 和 `assets/workbench/` 模板生成场景。
模型或模板变更后运行 `uv run --extra vision h1-build-scene` 重建。
生成场景放在 `outputs/scenes/workbench/`，日志、图片和遥测放在 `outputs/`。
`H1_2_SCENE_WORKSPACE` 可指定运行数据目录。

视觉依赖合成开关的已知外观和尺寸，并非任意真实开关识别器。
验收覆盖四种位置/姿态的 ON/OFF、食指接触、视觉复核及目标消失保护。
本次验收结果见 [架构验证说明](docs/architecture.md)。
现有完整机器人抓取在持物阶段失败，已通过重构前后全过程对照确认为原有问题。

## 模型和发布

两套资产并存：`assets/h1_2/` 为 Inspire 版本，`assets/h1_2_ftp/` 为 FTP 版本。
Newton 目前读取 FTP 扁平 MJCF，MuJoCo IK 读取同模型的模块化 MJCF。
资产来源及本地修改见 [资产来源](assets/ASSET_SOURCE.md)。

```bash
uv build
```

wheel 包含模型、网格、环境模板和默认示教抓姿，安装后可从其他目录加载。
`experiments/`、`tools/`、第三方研究源码和个人运行结果不包含在 wheel 中。

# H1_2 与 Inspire Hand 抓取调试

本项目提供 MuJoCo 手部抓取姿态编辑器，以及复用相同双手模型的完整 H1_2。每只 Inspire Hand 有 6 个主动关节、6 个传动从动关节；传动、限位和执行器直接定义在手部 XML 中。

## 安装与手部调试

```bash
uv sync --python 3.12
uv run python hand_grasp_editor.py
# 左手
uv run python hand_grasp_editor.py --hand left
```

uv 创建 `.venv/`，依赖版本由 `uv.lock` 锁定。手部工具在 CPU 上运行，默认仅安装 MuJoCo、NumPy 和 GLFW，不需要 Newton 或 GPU。

场景包含一只手、地面和 **10 × 5 × 5 cm、100 g** 的动态物块，初始为静态编辑模式。

| 操作 | 功能 |
| --- | --- |
| 左键拖手掌 | 平移整手 |
| Shift + 左键拖手 | 旋转整手 |
| 左键拖手指 | 使用含传动关系的 IK 调整该手指 |
| 右侧滑条 | 暂停时调整手掌 6D 位姿与 6 个主动关节 |
| 右键 / 中键拖动，滚轮 | 旋转 / 平移视角，缩放 |
| 空格 | 运行 PD 合拢和抬升测试 / 暂停并恢复调姿基准 |
| S / L / R | 保存姿态 / 加载 / 重置 |

渲染频率为 **50 Hz**，物理仿真为 **500 Hz**，每帧推进 10 个物理步。窗口跨显示器移动时会更新字体 DPI，支持 100%、150%、200% 等缩放。调姿基准自动保存至 `grasp_poses/<hand>.json`，下次启动自动加载。运行前记录基准，暂停后手、手指和物块全部恢复原位，方便反复修改和重试。完整操作、传动比例和格式见 [手部工具文档](docs/hand_grasp.md)。

## 自动合拢与抬升验证

在暂停状态摆好预抓取姿态，点击 **Run grasp** 或按空格：手指目标设为当前角度向内 **+0.1 rad**，拇指 yaw 目标保持不变，由 XML 的 PD 位置驱动器合拢。保持 1.5 秒后，在 2 秒内平滑抬高手掌 **10 cm**，再保持 1 秒并给出 PASS/FAIL。手掌通过动态腕部的 weld 跟踪目标移动，使碰撞求解器获得实际运动速度。

成功要求物块在最后至少 0.5 秒内持续上升 ≥5 cm、相对手掌滑移 ≤3 cm、保持手部受力接触且无地面支撑。运行时锁定调姿；暂停后恢复本次调好的基准，再次测试不会累加闭合量。默认张开的手需先手动调整到物块周围，才能进行有效抓取测试。

## 共享的手部模型

| 文件 | 内容 |
| --- | --- |
| `assets/mujoco_defaults.xml` | 命名 default 类：手部关节、PD、视觉、碰撞、环境接触、腕部跟踪及人形视觉参数 |
| `assets/h1_2/split/right_hand.xml`、`left_hand.xml` | 手部几何、惯量、6 条传动关系及 6 个驱动器，参数通过 class/childclass 继承 |
| `assets/h1_2/h1_2.xml` | 完整 H1_2，通过 MuJoCo `asset/model` 和 `attach` 装配上述双手 |
| `assets/h1_2/scene.xml` | 完整机器人与地面的默认 MuJoCo 场景 |
| `assets/hand_grasp/right_scene.xml`、`left_scene.xml` | 单手装配到动态腕部，由 weld 跟踪 mocap 目标，并添加物块 |
| `assets/h1_2/split/h1_2_without_hands.xml`、`.urdf` | 27 个身体关节的无手机器人 |
| `hand_grasp.py` | 场景状态、传动读取、手指 IK、接触与 JSON 姿态读写 |
| `hand_grasp_editor.py` | GLFW 交互窗口与 DPI 字体更新 |

完整机器人保留 **51 个物理关节、39 个主动关节、12 条手部传动约束**，以及浮动基座。双臂和腕关节名称保持不变。手掌惯量与腕部惯量分别定义，避免重复计算。

公共参数在 `assets/mujoco_defaults.xml` 中维护，修改后同时作用于左右手和引用它们的场景。手部 XML 保留各关节轴向、特殊限位、惯量和传动比例；通过 `childclass="inspire_hand"` 继承基础参数，主动关节显式使用 `class="inspire_active"`。修改后重新加载即可。完整 URDF 保留相同的 mimic 关系，并对齐拇指屈曲限位；MuJoCo 使用 XML 来执行传动约束。

查看完整机器人（macOS）：

```bash
uv run mjpython -m mujoco.viewer --mjcf assets/h1_2/scene.xml
```

Linux/Windows 使用 `uv run python -m mujoco.viewer --mjcf assets/h1_2/scene.xml`。独立抓取编辑器在 macOS 上仍直接使用 `python`。完整机器人保留浮动基座，未加入站立或平衡控制器。

`h1_2_12dof.*` 和 `h1_2_simplified.urdf` 保留为历史简化模型；默认场景使用修正后的完整 `h1_2.xml`。模型坐标、安装变换及来源见 [模型说明](assets/h1_2/README.md)。

## 验证

```bash
uv run python hand_grasp_editor.py --headless
uv run python hand_grasp_editor.py --headless --grasp-test
uv run python hand_grasp_editor.py --hand left --headless --frames 600
```

抓取场景采用椭圆摩擦锥、4 ms 接触时间常数和 2 ms（500 Hz）求解步长，手/物块滑动摩擦系数为 1.0。可以通过已保存的 `grasp_poses/<hand>.json` 复现自己的抓取姿态。

无界面命令可检查模型运行状态并输出抓取判定；姿态调整和接触观察请使用图形编辑器。编辑模式允许穿透；动力学使用凸包碰撞近似和限力驱动器，手部自碰撞关闭，稳定抓取仍需通过接触与抬升验证。

## 原有 Newton 实验

桌面和墙面开关实验保留，需要在支持 Newton 的系统上安装可选依赖：

```bash
uv sync --extra newton
uv run --extra newton python grasp_experiment.py
uv run --extra newton python switch_experiment.py
```

无界面桌面跟踪：

```bash
uv run --extra newton python grasp_experiment.py \
  --viewer null --device cpu --num-frames 600 \
  --target-count 5 --target-hold 2.0 --metrics-path tracking_results.csv
```

`grasp_env.py` 与 `wall_switch_env.py` 创建 Newton 场景，`robot_controller.py` 使用 MuJoCo 雅可比求右臂 7 关节 IK，再由 Newton 阻抗控制器跟踪。默认固定机器人基座、关闭接触；`--enable-contacts` 启用场景接触。它们尚未实现完整的闭手抬升状态机。

`mujoco_newton_tracking_example.csv` 为此前版本保存的 CPU 跟踪结果，不代表本次共享手部模型的重新测量；本次验证聚焦 MuJoCo 模型和编辑器。原 `requirements.txt` 保留 Newton 安装方式。

资产来自 Unitree 官方仓库，具体提交和本地模型修正见 [资产来源](assets/ASSET_SOURCE.md)。


## 完整 H1_2 腕部视觉墙面开关（MuJoCo）

此入口使用本仓库的完整 H1_2 和共享 Inspire 双手模型，固定骨盆，使用低刚度关节 PD、重力补偿与真实接触。腕部 RGB-D 图像先定位墙面翘板开关，再控制食指按上端开启、按下端关闭；撤手后由深度图确认状态。原有 Newton 实验和手部编辑器继续使用原来的入口。

```bash
python3 -m venv .venv-switch
.venv-switch/bin/python -m pip install -r requirements-switch.txt
.venv-switch/bin/python mujoco_switch.py
```

首次启动自动从 `assets/h1_2/h1_2.xml` 构建场景；模型修改后运行 `python build_wall_switch_scene.py` 重新生成。生成的 `environment/scene.xml` 和 `environment/robot_config.json` 不需要手动修改。

在 MuJoCo 三维窗口按 **B** 开启、**N** 关闭、**R** 重置、**空格** 暂停/继续，**G** 可测试小物块抓取。物理默认直接运行，控制目标经过限速，不在交互中瞬移关节。

```bash
.venv-switch/bin/python mujoco_switch.py --task switch-on
.venv-switch/bin/python mujoco_switch.py --headless --task switch-off --snapshot
.venv-switch/bin/python verify_wall_switch.py --switch-only
.venv-switch/bin/python verify_wall_switch.py
```

验收覆盖 4 种开关位置/姿态 × ON/OFF 共 8 组、食指真实接触、撤手后视觉确认，以及丢失视觉标记时禁止按压。完整验收另外检查无物块绑定的抓取与抬升。日志和图像输出到 `outputs/`。

视觉当前针对 110 mm 蓝色边框、白色翘板的合成开关，使用颜色、已知尺寸及模拟深度，并非任意真实开关识别器。目标定位不读取开关真实世界位姿，接触阶段使用关节状态反馈。手臂肩肘 PD 刚度 35 N·m/rad、腕部 14 N·m/rad，机器人各连杆开启重力补偿；场景启用接触并关闭机器人自碰撞。

代码分工：`build_wall_switch_scene.py` 构建完整机器人及任务环境，`switch_control.py` 负责 PD/IK/RGB-D，`switch_tasks.py` 负责交互状态机，`switch_display.py` 负责画面叠加，`mujoco_switch.py` 是运行入口。环境模板仅包含墙面、翘板、桌面小物块和工具传感器，复用仓库原有模型网格与传动。


## 三模块代码结构

腕部视觉任务的实现已拆分为三个目录：

| 模块 | 文件与职责 |
| --- | --- |
| 环境 `environment/` | `world.py`：模型加载、物理步进、接触与 RGB-D 采集；`build_scene.py`：复用仓库资产构建场景；XML/JSON：环境与控制参数模板 |
| 控制器 `controllers/` | `robot.py`：PD、IK 和手指目标；`vision.py`：RGB-D 定位和状态识别；`tasks.py`：抓取和开关状态机；`constants.py`：目标姿态 |
| 仿真 `simulation/` | `app.py`：主循环、窗口、按键与日志；`display.py`：画面叠加；`verify.py`：自动验收 |

调用关系：仿真 → 控制器 → 环境；环境不导入上层模块。根目录的 `mujoco_switch.py`、`build_wall_switch_scene.py`、`verify_wall_switch.py` 及 `switch_*.py` 为兼容旧命令的薄入口，不含重复实现。根目录旧 XML/JSON 是上一版保留的参考模板；当前构建只使用 `environment/` 中的模板。原有 Newton 实验及独立手部编辑器保持原入口。

```bash
.venv-switch/bin/python -m environment.build_scene
.venv-switch/bin/python -m simulation.app --task switch-on
.venv-switch/bin/python -m simulation.verify --switch-only
.venv-switch/bin/python -m simulation.verify
```

首次启动自动构建 `environment/scene.xml` 和 `environment/robot_config.json`。修改模板后需重建；PD、场景与相机采集在环境模块，感知及交互策略在控制器模块，显示与运行在仿真模块。生成文件和日志不提交。

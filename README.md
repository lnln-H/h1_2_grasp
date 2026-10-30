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
| 右侧滑条 | 手掌 6D 位姿与 6 个主动关节 |
| 右键 / 中键拖动，滚轮 | 旋转 / 平移视角，缩放 |
| 空格 | 切换静态编辑与动力学 |
| S / L / R | 保存姿态 / 加载 / 重置 |

窗口跨显示器移动时会更新字体 DPI，支持 100%、150%、200% 等缩放。姿态默认保存至 `grasp_poses/<hand>.json`。完整操作、传动比例和格式见 [手部工具文档](docs/hand_grasp.md)。

## 共享的手部模型

| 文件 | 内容 |
| --- | --- |
| `assets/h1_2/split/right_hand.xml`、`left_hand.xml` | 共享手部：局部坐标几何、惯量、碰撞、6 条传动约束及 6 个位置驱动器 |
| `assets/h1_2/h1_2.xml` | 完整 H1_2，通过 MuJoCo `asset/model` 和 `attach` 装配上述双手 |
| `assets/h1_2/scene.xml` | 完整机器人与地面的默认 MuJoCo 场景 |
| `assets/hand_grasp/right_scene.xml`、`left_scene.xml` | 通过同一机制将单手装配到可拖拽的 mocap 支架，并添加物块 |
| `assets/h1_2/split/h1_2_without_hands.xml`、`.urdf` | 27 个身体关节的无手机器人 |
| `hand_grasp.py` | 场景状态、传动读取、手指 IK、接触与 JSON 姿态读写 |
| `hand_grasp_editor.py` | GLFW 交互窗口与 DPI 字体更新 |

完整机器人保留 **51 个物理关节、39 个主动关节、12 条手部传动约束**，以及浮动基座。双臂和腕关节名称保持不变。手掌惯量与腕部惯量分别定义，避免重复计算。

手部 XML 是手模型的维护入口。修改后重新加载即可；已移除一次性的拆分、场景生成脚本和重复展开的手部配置。完整 URDF 保留相同的 mimic 关系，并对齐拇指屈曲限位；MuJoCo 使用 XML 来执行传动约束。

查看完整机器人（macOS）：

```bash
uv run mjpython -m mujoco.viewer --mjcf assets/h1_2/scene.xml
```

Linux/Windows 使用 `uv run python -m mujoco.viewer --mjcf assets/h1_2/scene.xml`。独立抓取编辑器在 macOS 上仍直接使用 `python`。完整机器人保留浮动基座，未加入站立或平衡控制器。

`h1_2_12dof.*` 和 `h1_2_simplified.urdf` 保留为历史简化模型；默认场景使用修正后的完整 `h1_2.xml`。模型坐标、安装变换及来源见 [模型说明](assets/h1_2/README.md)。

## 验证

```bash
uv run python hand_grasp_editor.py --headless
uv run python hand_grasp_editor.py --hand left --headless --frames 600
uv run python -m unittest discover -s tests -v
# 需要图形桌面
HAND_GRASP_GUI_TEST=1 uv run python -m unittest discover -s tests -v
```

检查包括整机与单手模型一致性、传动约束、整机内部传动动力学、手指 IK、碰撞、姿态往返、相机控制及字体 DPI 切换。编辑模式允许穿透；动力学使用凸包碰撞近似和限力驱动器，手部自碰撞关闭，稳定抓取仍需通过接触与抬升验证。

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

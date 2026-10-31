# Unitree H1_2 与共享 Inspire Hand 模型

`h1_2.xml` 是完整机器人入口，`scene.xml` 添加地面、灯光和相机。它们通过 MuJoCo 子模型装配复用 `split/left_hand.xml`、`split/right_hand.xml`，与独立抓取编辑器使用完全相同的手模型。

公共参数通过 [`../mujoco_defaults.xml`](../mujoco_defaults.xml) 中的命名 default 类复用。左右手使用 `inspire_hand`、`inspire_active`、`inspire_visual`、`inspire_collision`；完整与无手身体使用 `h1_body`、`h1_visual`。模型节点保留几何、惯量、轴向和各自不同的限位。全局 option 仍在模型中显式设置。

## 关节与传动

- 身体：27 个主动关节，双腿 12、腰部 1、双臂（含腕）14。
- 每只手：12 个物理关节，6 个主动、6 个从动。
- 完整模型：51 个物理关节、39 个主动关节、12 条传动等式，另有浮动基座。
- 四指的 intermediate 按 proximal 的 1 倍随动；拇指 intermediate/distal 按 proximal_pitch 的 1.6/2.4 倍随动。
- 拇指屈曲主动范围为 `0～0.5 rad`，同时满足从动关节限位；四指为 `0～1.7 rad`，拇指旋转为 `-0.1～1.3 rad`。

比例来自原始 URDF mimic 定义。MuJoCo 通过手部 XML 中的 `equality/joint` 实现传动，仅主动关节具有位置驱动器。URDF 作为等价描述保留，MuJoCo 的 URDF 导入器不执行 mimic。

## 装配与坐标

共享手部根 `L_hand_base_link` / `R_hand_base_link` 位于自身局部原点，不含 mocap 或编辑器世界位姿。完整机器人将其装配到相应 `*_wrist_yaw_link` 的 frame 上：

| 手 | 平移（m） | 四元数（wxyz） |
| --- | --- | --- |
| 左 | `0.054 0 0` | `0.707106781187 0 0 0.707106781187` |
| 右 | `0.054 0 0` | `0 0.707106781187 -0.707106781187 0` |

独立抓取场景将相同子模型装配到带 freejoint 的动态腕部支架，腕部通过 weld 跟踪 world 下的 mocap 目标，确保接触求解器获得实际运动速度。驱动和碰撞参数在公共 defaults 文件中维护，手部惯量与传动比例在手部模型中维护。腕部使用自身惯量，手掌使用自身惯量，未重复计算。

`split/h1_2_without_hands.*` 为无手身体模型。`h1_2_12dof.*`、`h1_2_simplified.urdf` 保留为历史简化版本，不用于默认整机可视化。

## 查看

从仓库根目录运行，macOS 使用：

```bash
uv sync
uv run mjpython -m mujoco.viewer --mjcf assets/h1_2/scene.xml
```

Linux/Windows 将 `mjpython` 换为 `python`。模型保留浮动基座，未配置站立平衡控制器。手部调姿工具见 [操作文档](../../docs/hand_grasp.md)。

来源见 [资产记录](../ASSET_SOURCE.md)。

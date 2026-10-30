# MuJoCo 手部抓取姿态编辑器

## 安装和启动

在仓库目录运行：

```bash
uv sync --python 3.12
uv run python hand_grasp_editor.py
uv run python hand_grasp_editor.py --hand left
```

uv 会创建 `.venv/`，`uv.lock` 锁定依赖。默认安装 MuJoCo、NumPy、GLFW，不需要 GPU、Newton 或训练框架。可在 macOS/Linux 的图形桌面运行。这里使用主线程上的独立 GLFW 窗口，在 macOS 上直接使用 `python`，不需要 `mjpython`。

窗口在不同显示器之间移动时，会按当前 framebuffer 与窗口尺寸之比更新 MuJoCo 字体，保持文字的逻辑尺寸一致，也支持 150% 等分数缩放。

已有 Newton 实验的依赖作为可选项保留：`uv sync --extra newton`。`requirements.txt` 继续用于原有 Newton 安装流程。

## 模型拆分

完整机器人 `assets/h1_2/h1_2.xml` 与独立场景共享手部子模型；`h1_2.urdf` 保留对应的传动描述并对齐拇指限位。已拆分的描述文件位于 `assets/h1_2/split/`：

| 描述文件 | 内容 |
| --- | --- |
| `h1_2_without_hands.xml` / `.urdf` | 无手人形机器人，保留双臂、腕关节和 27 个身体关节 |
| `right_hand.xml` / `.urdf` | 右手，6 个主动关节 + 6 个从动关节 |
| `left_hand.xml` / `.urdf` | 左手，6 个主动关节 + 6 个从动关节 |

左右手的根坐标系分别是 `R_hand_base_link`、`L_hand_base_link`。上游 MJCF 将手掌几何、惯量合并到了腕部；拆分后的手指已变换到手掌局部坐标系，使用 URDF 的手掌惯量，无手机器人也已恢复腕部自身的惯量。所有网格继续引用现有 `assets/h1_2/meshes/`，没有复制 STL。

手掌相对腕部 `*_wrist_yaw_link` 的安装变换：

| 手 | 平移（米） | 四元数（wxyz） |
| --- | --- | --- |
| 右 | `(0.054, 0, 0)` | `(0, √0.5, -√0.5, 0)` |
| 左 | `(0.054, 0, 0)` | `(√0.5, 0, 0, √0.5)` |

以后将手接回机械臂时，使用这个变换连接手掌根与腕部。编辑器保存的是**手掌根**位姿。

Inspire Hand 保留 12 个物理关节，但只有 **6 个主动自由度**：食指、中指、无名指、小指屈曲，以及拇指旋转（yaw）、屈曲（pitch）。手部 XML 直接包含来自原始 URDF 的 6 个 joint equality 约束和 6 个主动关节位置驱动器；几何、惯量、传动比例、关节限位和驱动参数都在该文件中维护。

| 从动关节 | 主动关节 | 关系（弧度） |
| --- | --- | --- |
| 食指/中指/无名指/小指 intermediate | 同指 proximal | `q_intermediate = q_proximal` |
| 拇指 intermediate | 拇指 proximal_pitch | `q_intermediate = 1.6 * q_pitch` |
| 拇指 distal | 拇指 proximal_pitch | `q_distal = 2.4 * q_pitch` |

编辑模式精确重建从动角度；动力学模式由 MuJoCo 等式约束施加传动关系，存在求解器的数值容差，不会每帧强行覆盖从动关节。手指 IK 使用含传动比例的雅可比 `J_active = J_full * coupling`，拖动从动指节也只调整相应主动关节。

主动限位同时满足从动关节范围：四指屈曲 `0～1.7 rad`，拇指旋转 `-0.1～1.3 rad`，拇指屈曲 `0～0.5 rad`。拇指屈曲的上限取 `min(0.6, 0.8/1.6, 1.2/2.4)=0.5 rad`，下限由从动关节限制为 0。传动比例取自本仓库 URDF，未对硬件实测标定。

URDF 保留上游 mimic 标签。MuJoCo 的 URDF 导入器不会自动实现 mimic；使用 MuJoCo 时应加载 `.xml`，以启用传动约束。

完整机器人和抓取场景都直接装配共享手部 XML，例如右手场景：

```xml
<asset>
  <model name="right_hand" file="../h1_2/split/right_hand.xml"/>
</asset>
<worldbody>
  <body name="hand_mount" mocap="true" pos="-0.14 -0.07 0.10"
        quat="0 0.707106781187 -0.707106781187 0">
    <attach model="right_hand" body="R_hand_base_link" prefix=""/>
  </body>
</worldbody>
```

`right_scene.xml` 和 `left_scene.xml` 只定义支架、地面、动态物块、灯光和显示设置，没有重复的手部子树或传动配置。修改 `split/right_hand.xml` 或 `left_hand.xml` 后重启编辑器即可生效，无需生成场景。一次性的拆分、场景生成脚本已移除。

手部根在自身局部原点，不含 mocap 和世界位姿。抓取场景把它装配到 mocap 支架；完整 H1_2 把它装配到腕部安装 frame。Python 从加载后的模型读取 equality，用于静态模式下的从动角度同步和 IK 雅可比；`mj_forward` 本身不会将任意设置的关节角投影到等式约束上，因此这部分编辑逻辑仍需保留。

## 场景

- 单位：米、千克、秒，右手坐标系、Z 向上。
- 物块完整边长：`(0.10, 0.05, 0.05)` 米；MJCF 的 `size="0.05 0.025 0.025"` 是半边长。
- 物块质量：`0.1 kg`，初始中心 `(0.04, 0, 0.025)`，放在地面上。
- 手掌安装在 mocap 支架上，支持 6D 位姿编辑，没有整个人形或手臂。
- 默认静态编辑，不会因为重力或接触反力打乱手动摆放的姿态。

## 操作

| 操作 | 效果 |
| --- | --- |
| 左键拖手掌 | 在当前相机平面内平移整只手 |
| Shift + 左键拖手的任意部位 | 绕相机的上、右方向旋转整只手 |
| 左键拖手指 | 点 IK，只调整该手指的主动自由度，从动关节自动联动，仅编辑模式可用 |
| 右侧 X/Y/Z 滑条 | 分别调整世界坐标位置，可控制视线深度方向 |
| 右侧 Roll/Pitch/Yaw 滑条 | 精确调整整手姿态，单位度，`R=Rz(yaw) Ry(pitch) Rx(roll)` |
| 右侧手指滑条 | 调整 6 个主动关节；编辑模式联动改角度，动力学模式改 6 个电机目标 |
| 面板上的滚轮 | 上下滚动，访问下方的主动关节滑条 |
| 右键拖动 / 中键拖动 / 画面滚轮 | 旋转视角 / 平移视角 / 缩放 |
| 空格 / Simulate / Pause | 编辑与动力学模式切换 |
| O / C / Open / Close fingers | 主动关节归零 / 达到满足传动限位的上限，从动关节随动 |
| S / L | 保存 / 加载当前姿态 |
| R | 重置手、物块、关节及仿真状态 |
| V | 显示或隐藏场景接触点 |
| Esc | 退出 |

建议先用 X/Y/Z 滑条把手放到物块旁，再旋转手掌和闭合手指；拖手指时优先选择靠近指尖的区域。手指 IK 只有该手指的关节参与，目标超出其可达空间时不会完全跟随光标；滑条可继续逐关节精调。点击背景后拖动也能旋转视角。

窗口左上角显示选中的刚体、手与物块的接触点数量及最大穿透深度（mm）。场景中的青色接触标记也可能包含物块与地面的接触，左上角计数仅统计手与物块。

编辑模式允许几何重叠，并会报告穿透。空格启动动力学后，物块是自由刚体，手指用限力位置驱动器保持目标；暂停时捕获实际关节角，避免跳回未达到的目标。手掌仍由 mocap 固定，可手动上移来观察物块是否跟随。手掌直接拖动属于运动学移动，应缓慢小幅操作。

动力学是初步接触调试：碰撞使用 MuJoCo 对 STL 网格的凸包近似，关闭手部自碰撞；每个主动关节位置刚度为 `3 Nm/rad`、阻尼 `0.05 Nms/rad`，力矩限制 `±1 Nm`，从动关节没有独立执行器，时间步 `1 ms`。编辑时的夹住外观或接触点数量**不代表稳定抓取**。实际抓取评估还需检查穿透、接触力、抬升结果，并校准碰撞体、摩擦与执行器参数。

## 保存和复现

默认保存到 `grasp_poses/right.json` 或 `left.json`（已加入 gitignore）。可指定路径或启动时加载：

```bash
uv run python hand_grasp_editor.py --pose grasp_poses/my_grasp.json
uv run python hand_grasp_editor.py --load grasp_poses/my_grasp.json
uv run python hand_grasp_editor.py --hand left --load grasp_poses/left.json
```

JSON 版本为 2，包含手侧、坐标系名称、手掌世界位姿 `hand_world`、物块世界位姿 `block_world`、手掌相对物块位姿 `hand_in_block`、6 个主动关节实际角度 `joints`、6 个电机目标 `joint_targets`、12 个物理关节的实际角度快照 `all_joints` 及接触摘要。长度单位为米，关节角为弧度，四元数顺序为 **wxyz**。

加载会恢复手和物块位姿，进入编辑模式，以保存的**主动关节实际角度**为新目标，按传动关系重建从动角度。兼容此前版本 1 的 12 关节文件：只读取其中的主动角度，忽略原先独立摆放的从动角度，因此旧文件的手形可能改变。MuJoCo 动力学采用软关节限位，因此保存的实际角度可能略超限，加载时会夹到包含传动限制的范围。速度、接触求解器状态和历史不保存，这个 JSON 是姿态记录，不是仿真检查点。

## 验证

```bash
# 无窗口动力学运行
uv run python hand_grasp_editor.py --headless
uv run python hand_grasp_editor.py --hand left --headless --frames 600

# 模型编译、拆分前后运动学、限位、IK、碰撞、JSON 往返
uv run python -m unittest discover -s tests -v

# 需要图形桌面；真实窗口中的拾取、拖拽、滑条与快捷键集成检查
HAND_GRASP_GUI_TEST=1 uv run python -m unittest discover -s tests -v

# 打开窗口，渲染后截图并自动退出
uv run python hand_grasp_editor.py --frames 5 --screenshot /tmp/hand_grasp.png
```

`hand_grasp.py` 提供不创建窗口的 `GraspEditor` 状态、IK、碰撞与姿态读写接口；`hand_grasp_editor.py` 提供 GLFW 交互窗口。原有 Newton 实验脚本保留。

模型来源及许可说明沿用 [资产来源](../assets/ASSET_SOURCE.md)。

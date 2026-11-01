# MuJoCo 手部抓取姿态编辑器

## 安装和启动

在仓库目录运行：

```bash
uv sync --python 3.12
uv run python scripts/hand_grasp_editor.py
uv run python scripts/hand_grasp_editor.py --hand left
```

uv 会创建 `.venv/`，`uv.lock` 锁定依赖。默认安装 MuJoCo、NumPy、GLFW，不需要 GPU、Newton 或训练框架。可在 macOS/Linux 的图形桌面运行。这里使用主线程上的独立 GLFW 窗口，在 macOS 上直接使用 `python`，不需要 `mjpython`。

窗口在不同显示器之间移动时，会按当前 framebuffer 与窗口尺寸之比更新 MuJoCo 字体，保持文字的逻辑尺寸一致，也支持 150% 等分数缩放。

渲染目标为 **50 Hz**（每帧 20 ms），物理仿真为 **500 Hz**（每步 2 ms）。每个运行帧推进 10 个物理步，手指 PD、腕部跟踪和接触求解均在每个物理步执行。关闭垂直同步，由应用按 50 Hz 节拍调度；实际绘制速度仍取决于机器负载。暂停时不推进物理时间。`--frames` 按 50-Hz 帧计数，例如 250 帧对应 5 秒仿真。

已有 Newton 实验的依赖作为可选项保留：`uv sync --extra newton`。`requirements.txt` 继续用于原有 Newton 安装流程。

## 使用 default 共享参数

公共参数集中在 [`src/h1_2_wbc/assets/mujoco_defaults.xml`](../src/h1_2_wbc/assets/mujoco_defaults.xml)，模型通过 `<include>` 引入，以 `class` / `childclass` 继承：

| 类 | 维护内容 | 使用位置 |
| --- | --- | --- |
| `grasp_contact` | 摩擦、接触时间常数及阻抗 | 手部和环境碰撞类的父类 |
| `inspire_collision` | 网格碰撞、分组、掩码、接触维度 | 手部碰撞 geom |
| `environment_contact` | 环境碰撞掩码，继承相同接触参数 | 地面和物块 geom |
| `inspire_hand` | 关节阻尼、armature、常规范围，PD 增益及传动约束参数 | 手部根的 childclass、position 驱动器及 equality |
| `inspire_active` | 主动关节的总力矩限幅 | 6 个主动 joint，继承 inspire_hand |
| `inspire_visual` | 显示网格、颜色和关闭视觉网格碰撞 | 手部视觉 geom |
| `grasp_tracking` | 动态腕部跟踪的约束参数 | hand_tracking weld |
| `h1_body` / `h1_visual` | 身体关节公共属性、人形显示网格和颜色 | 完整和无手 H1_2 身体 |

例如共享手部的 PD 设置为：

```xml
<default class="inspire_hand">
  <position kp="10" kv="0.05" ctrlrange="0 1.7" forcerange="-20 20"/>
  <!-- 其他默认参数见共享文件 -->
</default>
```

左右手的实例只写驱动器名称、关节引用和特殊范围：

```xml
<position class="inspire_hand" name="R_index_proximal_joint"
          joint="R_index_proximal_joint"/>
```

调整最大力矩时，同时修改 `inspire_hand` 中 position 的 `forcerange` 和 `inspire_active` 中 joint 的 `actuatorfrcrange`。调整公共摩擦或接触刚度时，修改父类 `grasp_contact` 即可。特殊关节范围、轴向、惯量、安装变换和 mimic 比例仍在模型节点上定义。

使用命名类限制继承范围，避免手部参数影响躯干或视觉网格。`option`、`compiler` 等全局元素不属于 MJCF default 的可继承参数，仍在各模型中显式设置，保持渲染 50 Hz、物理 500 Hz。

## 模型拆分

完整机器人 `src/h1_2_wbc/assets/h1_2/h1_2.xml` 与独立场景共享手部子模型；`h1_2.urdf` 保留对应的传动描述并对齐拇指限位。已拆分的描述文件位于 `src/h1_2_wbc/assets/h1_2/split/`：

| 描述文件 | 内容 |
| --- | --- |
| `h1_2_without_hands.xml` / `.urdf` | 无手人形机器人，保留双臂、腕关节和 27 个身体关节 |
| `right_hand.xml` / `.urdf` | 右手，6 个主动关节 + 6 个从动关节 |
| `left_hand.xml` / `.urdf` | 左手，6 个主动关节 + 6 个从动关节 |

左右手的根坐标系分别是 `R_hand_base_link`、`L_hand_base_link`。上游 MJCF 将手掌几何、惯量合并到了腕部；拆分后的手指已变换到手掌局部坐标系，使用 URDF 的手掌惯量，无手机器人也已恢复腕部自身的惯量。所有网格继续引用现有 `src/h1_2_wbc/assets/h1_2/meshes/`，没有复制 STL。

手掌相对腕部 `*_wrist_yaw_link` 的安装变换：

| 手 | 平移（米） | 四元数（wxyz） |
| --- | --- | --- |
| 右 | `(0.054, 0, 0)` | `(0, √0.5, -√0.5, 0)` |
| 左 | `(0.054, 0, 0)` | `(√0.5, 0, 0, √0.5)` |

以后将手接回机械臂时，使用这个变换连接手掌根与腕部。编辑器保存的是**手掌根**位姿。

Inspire Hand 保留 12 个物理关节，但只有 **6 个主动自由度**：食指、中指、无名指、小指屈曲，以及拇指旋转（yaw）、屈曲（pitch）。手部 XML 包含来自原始 URDF 的 6 个 joint equality 关系和 6 个主动关节驱动器；公共动力学、碰撞和驱动参数从共享 defaults 文件继承。

| 从动关节 | 主动关节 | 关系（弧度） |
| --- | --- | --- |
| 食指/中指/无名指/小指 intermediate | 同指 proximal | `q_intermediate = q_proximal` |
| 拇指 intermediate | 拇指 proximal_pitch | `q_intermediate = 1.6 * q_pitch` |
| 拇指 distal | 拇指 proximal_pitch | `q_distal = 2.4 * q_pitch` |

编辑模式精确重建从动角度；动力学模式由 MuJoCo 等式约束施加传动关系，存在求解器的数值容差，不会每帧强行覆盖从动关节。手指 IK 使用含传动比例的雅可比 `J_active = J_full * coupling`，拖动从动指节也只调整相应主动关节。

主动限位同时满足从动关节范围：四指屈曲 `0～1.7 rad`，拇指旋转 `-0.1～1.3 rad`，拇指屈曲 `0～0.5 rad`。拇指屈曲的上限取 `min(0.6, 0.8/1.6, 1.2/2.4)=0.5 rad`，下限由从动关节限制为 0。传动比例取自本仓库 URDF，未对硬件实测标定。500 Hz 下，大幅关节目标阶跃会产生短暂传动偏差，约需 100 ms 建立时间。

URDF 保留上游 mimic 标签。MuJoCo 的 URDF 导入器不会自动实现 mimic；使用 MuJoCo 时应加载 `.xml`，以启用传动约束。

完整机器人和抓取场景都直接装配共享手部 XML，例如右手场景：

```xml
<asset>
  <model name="right_hand" file="../h1_2/split/right_hand.xml"/>
</asset>
<worldbody>
  <body name="hand_mount" pos="-0.14 -0.07 0.10"
        quat="0 0.707106781187 -0.707106781187 0">
    <freejoint name="hand_root_free"/>
    <inertial pos="0 0 0" mass="0.001" diaginertia="0.000001 0.000001 0.000001"/>
    <attach model="right_hand" body="R_hand_base_link" prefix=""/>
  </body>
  <body name="hand_target" mocap="true" pos="-0.14 -0.07 0.10"
        quat="0 0.707106781187 -0.707106781187 0"/>
</worldbody>
<equality>
  <weld name="hand_tracking" body1="hand_mount" body2="hand_target"
        relpose="0 0 0 1 0 0 0" solref="0.006 1" solimp="0.99 0.999 0.001"/>
</equality>
```

`right_scene.xml` 和 `left_scene.xml` 只定义腕部支架、mocap 目标、地面、动态物块、灯光和显示设置，没有重复的手部子树或传动配置。修改共享手部 XML 后重启即可生效，无需生成场景。

共享手部根在自身局部原点，不含 mocap 和世界位姿。抓取场景将其装配到带 freejoint 的动态腕部支架，通过 weld 跟踪 mocap 目标；完整 H1_2 将其装配到腕部安装 frame。支架额外质量为 1 g，不改变共享手部惯量。Python 从模型读取 equality，用于静态模式下的从动角度同步和 IK 雅可比；`mj_forward` 不会自动将任意关节角投影到等式约束上，因此保留这部分编辑逻辑。

暂停时同时设置 mocap 目标和动态腕部的 qpos。运行时只移动目标，腕部与手通过约束动力学运动，接触求解器获得真实手部速度。位姿记录和抓取判定使用实际手掌位姿，包含跟踪误差，而非仅使用目标位姿。

## 场景

- 单位：米、千克、秒，右手坐标系、Z 向上。
- 物块完整边长：`(0.10, 0.05, 0.05)` 米；MJCF 的 `size="0.05 0.025 0.025"` 是半边长。
- 物块质量：`0.1 kg`，初始中心 `(0.04, 0, 0.025)`，放在地面上。
- 手掌安装在动态腕部支架上，通过 weld 跟踪 mocap 目标，支持 6D 位姿编辑，没有整个人形或手臂。
- 默认静态编辑，不会因为重力或接触反力打乱手动摆放的姿态。

## 操作

| 操作 | 效果 |
| --- | --- |
| 左键拖手掌 | 在当前相机平面内平移整只手 |
| Shift + 左键拖手的任意部位 | 绕相机的上、右方向旋转整只手 |
| 左键拖手指 | 点 IK，只调整该手指的主动自由度，从动关节自动联动，仅编辑模式可用 |
| 右侧 X/Y/Z 滑条 | 分别调整世界坐标位置，可控制视线深度方向 |
| 右侧 Roll/Pitch/Yaw 滑条 | 精确调整整手姿态，单位度，`R=Rz(yaw) Ry(pitch) Rx(roll)` |
| 右侧手指滑条 | 暂停时调整 6 个主动关节，其他关节自动联动；运行时锁定 |
| 面板上的滚轮 | 上下滚动，访问下方的主动关节滑条 |
| 右键拖动 / 中键拖动 / 画面滚轮 | 旋转视角 / 平移视角 / 缩放 |
| 空格 / Run grasp / Pause | 运行自动合拢、抬升测试 / 暂停并恢复调姿基准 |
| O / C / Open / Close fingers | 主动关节归零 / 达到满足传动限位的上限，从动关节随动 |
| S / L | 保存调姿基准 / 加载已保存基准 |
| R | 重置手、物块、关节及仿真状态 |
| V | 显示或隐藏场景接触点 |
| Esc | 退出 |

建议先用 X/Y/Z 滑条把手放到物块旁，再旋转手掌和闭合手指；拖手指时优先选择靠近指尖的区域。手指 IK 只有该手指的关节参与，目标超出其可达空间时不会完全跟随光标；滑条可继续逐关节精调。点击背景后拖动也能旋转视角。

窗口左上角显示选中的刚体、手与物块的接触点数量及最大穿透深度（mm）。场景中的青色接触标记也可能包含物块与地面的接触，左上角计数仅统计手与物块。

## 自动抓取测试

暂停时可以拖动手掌、旋转整手、拖动手指或调整滑条。先将手放到物块周围，调出接近接触的预抓取姿态，再按空格或 **Run grasp**：

1. 自动记录当前手掌、6 个主动关节和物块的位姿，写入选定的 JSON，作为本次调姿基准。
2. 从基准姿态开始物理仿真。四指屈曲和拇指屈曲的目标为 `当前实际角度 + 0.1 rad`，按模型限位截断；拇指 yaw 目标固定为运行前角度。六个关节均由 XML 的限力 PD 位置驱动器控制，手指角度不会直接跳到目标。
3. 合拢保持 **1.5 秒**，然后用平滑曲线沿世界 Z 轴抬升手掌 **10 cm**，用时 **2 秒**；手掌 XY 和朝向保持不变，手指继续保持 PD 目标。
4. 在高处保持 **1 秒**，检查物块是否被带起。整个判定流程为 **4.5 秒仿真时间**，界面显示 closing / lifting / holding / done。

成功必须在最后保持阶段的结尾连续至少 **0.5 秒**同时满足：物块相对测试起点上升至少 **5 cm**；物块相对手掌的位置较抬升开始时偏移不超过 **3 cm**；手与物块之间的法向接触力合计大于 **0.05 N**；物块未由地面接触力支撑。短暂弹起、接触后滑落、空抓或物块留在地面均判失败。

结束后界面显示 **Last grasp: PASS / FAIL**、物块上升高度和连续保持时长。此结果记录判定窗口内的表现；仿真会继续保持手掌和 PD 目标，便于观察后续是否滑落。默认张开的手远离物块，直接运行通常会空抓失败，需要先手动调姿。

运行时禁止手掌拖拽、位姿滑条和手指编辑，视角仍可调整。任何阶段按 **Pause** 都会停止仿真，恢复该次运行前的手掌、手指和物块基准位姿，并清零速度及仿真时间。再次运行从调姿基准重新计算合拢目标，不会累积上一次的 `+0.1 rad`。若上次测试已完成，保留其 Last grasp 结果供参考。

动力学是初步接触调试：碰撞使用 MuJoCo 对 STL 网格的凸包近似，关闭手部自碰撞；每个主动关节位置刚度为 `10 Nm/rad`、阻尼 `0.05 Nms/rad`，执行器及主动关节的力矩限制均为 `±20 Nm`，从动关节没有独立执行器，物理频率 `500 Hz`、时间步 `2 ms`。编辑时的夹住外观或接触点数量**不代表稳定抓取**。实际抓取评估还需检查穿透、接触力、抬升结果，并校准碰撞体、摩擦与执行器参数。

## 碰撞与接触设置

| 项目 | 当前设置 | 说明 |
| --- | --- | --- |
| 视觉网格 | `contype=0, conaffinity=0, group=1` | 仅用于显示 |
| 手部碰撞网格 | `contype=1, conaffinity=2, group=3` | 与物块和地面碰撞，关闭手部自碰撞；group 隐藏不影响碰撞 |
| 物块和地面 | `contype=2, conaffinity=3` | 与手部及环境产生接触 |
| 手/物块摩擦 | `1.0 0.01 0.001` | 滑动、扭转、滚动参数；滑动系数维持 1.0 |
| 接触维度 | `condim=4` | 法向、两向切向摩擦、扭转摩擦；不启用滚动摩擦 |
| 接触刚度 | `solref="0.004 1"` | 接触时间常数 4 ms、阻尼比 1 |
| 接触阻抗 | `solimp="0.95 0.99 0.001"` | 手部、物块和地面使用一致的阻抗设置 |
| 抓取场景求解 | `cone="elliptic", impratio=10` | 椭圆摩擦锥，提高摩擦约束相对阻抗 |
| 渲染 / 物理频率 | `50 Hz / 500 Hz` | 每帧 20 ms，推进 10 个 2-ms 物理步 |
| 传动 / 腕部跟踪时间常数 | `4 ms / 6 ms` | 至少覆盖两个物理步，避免使用不适配新步长的过硬约束 |

检查中，碰撞过滤正常，但原接触组合的有效时间常数为 15 ms，合拢瞬间可有约 3.7 mm 穿透。直接移动 mocap 手部会让几何位置变化而求解器手部速度仍为零，影响抬升时的切向摩擦响应。仅调硬接触不足以解决此问题；动态腕部跟踪修复使物块能通过实际接触力随手运动，物块始终保留独立 freejoint。

## 保存和复现

默认保存到 `grasp_poses/right.json` 或 `left.json`（已加入 gitignore）。每次运行前自动保存，关闭窗口时也会保存；运行中保存或退出时保留的是调姿基准，不会覆盖为抬升后的仿真位姿。下次启动自动加载选定路径中已存在的文件，进入暂停调姿状态。`S` 可立即保存；`L` 停止当前测试并读回文件中的基准。

可以指定其他基准文件，存在时会自动加载，也可显式加载：

```bash
uv run python scripts/hand_grasp_editor.py --pose grasp_poses/my_grasp.json
uv run python scripts/hand_grasp_editor.py --load grasp_poses/my_grasp.json
uv run python scripts/hand_grasp_editor.py --hand left --load grasp_poses/left.json
```

JSON 版本为 2，包含手侧、坐标系名称、手掌世界位姿 `hand_world`、物块世界位姿 `block_world`、手掌相对物块位姿 `hand_in_block`、6 个主动关节实际角度 `joints`、6 个电机目标 `joint_targets`、12 个物理关节的实际角度快照 `all_joints` 及接触摘要。长度单位为米，关节角为弧度，四元数顺序为 **wxyz**。

保存的是调姿基准中的主动关节实际角度；可选的 `grasp_test` 字段为上一次已完成的测试摘要。加载会恢复手和物块位姿，进入暂停模式，以保存的**主动关节实际角度**为新目标，按传动关系重建从动角度。兼容此前版本 1 的 12 关节文件：只读取其中的主动角度，忽略原先独立摆放的从动角度，因此旧文件的手形可能改变。MuJoCo 动力学采用软关节限位，因此保存的实际角度可能略超限，加载时会夹到包含传动限制的范围。速度、接触求解器状态和历史不保存，这个 JSON 是姿态记录，不是仿真检查点。

## 验证

```bash
# 无窗口动力学运行
uv run python scripts/hand_grasp_editor.py --headless
uv run python scripts/hand_grasp_editor.py --hand left --headless --frames 600

# 无窗口执行自动抓取测试；默认运行 5 秒并输出判定 JSON
uv run python scripts/hand_grasp_editor.py --headless --grasp-test
uv run python scripts/hand_grasp_editor.py --headless --grasp-test --pose grasp_poses/my_grasp.json

# 打开窗口，渲染后自动退出
uv run python scripts/hand_grasp_editor.py --frames 5
```

`h1_2_wbc.runtime.hand_editor.GraspEditor` 提供不创建窗口的编辑会话；环境、手指 IK 和抓取任务分别位于 `envs.hand`、`controllers.finger_ik` 和 `tasks.hand_grasp`。`scripts/hand_grasp_editor.py` 提供 GLFW 窗口。Newton 实验位于外部 `experiments/`。安装与完整目录结构见 [架构说明](architecture.md)。

模型来源及许可说明沿用 [资产来源](../src/h1_2_wbc/assets/ASSET_SOURCE.md)。

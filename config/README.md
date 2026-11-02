# 运行配置

所有入口使用 Hydra；不再使用 argparse 的 `--task`、`--headless` 等选项。
用 `key=value` 覆盖 YAML，用 `--cfg job --resolve` 查看最终配置，用 `--multirun` 批量运行。
不认识的字段会报错；不必用 `+` 绕过检查。

| 文件/目录 | 内容 |
| --- | --- |
| `config.yaml` | 整机公共入口、组合默认组、运行时长、成功后保留窗口、界面及输出 |
| `switch.yaml` | 选择 switch 的实验入口 |
| `simulation/mujoco.yaml` | Newton 原生 MuJoCo CPU 后端、物理/控制/渲染频率、碰撞参数、CPU 接触标记尺寸、机器人 XML 路径、浮动基座和重力 |
| `controller/pd.yaml` | PD、关节速度/加速度限制、初始左臂姿态、手型、IK 和末端朝向 |
| `viewer/default.yaml` | 整机 ViewerGL 开关、尺寸、视角、刷新率、相机/接触显示和按键 |
| `task/grasp.yaml` | 物块随机位置范围、安全转移高度、垂直下降、闭指、试抬、抬升、保持及成功判据 |
| `task/switch.yaml` | ON/OFF 目标、按压路径、阶段时长和视觉确认 |
| `scene/grasp.yaml`、`scene/switch.yaml` | 场景 XML、传感器附件 XML、机器人初始位姿、相机分辨率、ViewerGL 地面颜色；switch 场景还配置双稳态机构 |
| `perception/rgbd.yaml` | 颜色、深度、平面拟合和开关状态识别参数 |
| `editor.yaml`、`task/hand.yaml` | 独立手编辑器启动选项及闭指/抬升测试 |
| `model.yaml`、`export.yaml` | 官方 URDF 转换和整机 XML 导出的输入输出路径 |
| `verify.yaml` | 环境导入、接触、时序和重置的验收参数 |

几何、质量、惯量、关节、mimic 和碰撞掩码来自资产 XML；运行策略和可调参数来自
Hydra。场景生成器只装配 XML、挂载相机和应用配置，不在 Python 中创建桌子、物块
或开关。相对资产路径相对于包内 assets；输出路径相对于工作目录，绝对路径也可用。

默认物理 500 Hz、控制 50 Hz、界面 50 Hz，相机采样上限 20 Hz。任务关节目标以
50 Hz 更新，PD 力矩在每个 500 Hz 物理子步按当前状态重新计算。整机的身体、手臂、手腕和手部 PD 增益从 `controller/pd.yaml` 读取，
每次环境步进固定使用这些增益；动作只包含身体和手部关节目标位置。修改频率时，物理频率必须是控制频率的整数倍。

`simulation.robot.floating_base=false` 为默认值，在生成场景中移除骨盆 freejoint；
设为 `true` 可启用浮动基座。不修改官方源模型，也不影响物块的自由关节。
`simulation.gravity=[0.0,0.0,-9.81]` 同时应用于 grasp、switch 和独立手编辑器；
所有刚体的 `gravcomp` 保持为零；整机控制器按 `controller.gravity_compensation`
选择的左右臂关节计算并叠加电机重力前馈 `g(q)`。基座开关用于整机环境，独立手工具仍通过 mocap/weld
控制腕部轨迹，并在重力下模拟手指和物块。当前没有站立平衡控制器。

```bash
uv run --extra newton --extra vision h1-workbench task=grasp run.headless=true run.seconds=1
uv run --extra newton --extra vision h1-workbench task=switch task.desired_on=false run.headless=true
uv run h1-build-scene task=switch
uv run h1-workbench task=grasp simulation.robot.floating_base=true
uv run h1-workbench task=switch --cfg job --resolve
uv run h1-workbench task=grasp run.camera_window=true run.show_contacts=true
uv run python scripts/hand_grasp_editor.py hand=left show_contacts=true
```

`task=switch` 自动选择 `scene/switch.yaml`；各任务的 `initial_site` 和 `initial_rotation`
配置控制器的初始观测姿态。开关初始状态默认与目标相反。
显式设置 `task.initial_angle` 可覆盖该规则；任务入口将计算出的初始角写入场景配置，环境只读取场景物理参数。`run.require_success=true` 会在任务未完成
或失败时返回非零退出状态。每次运行保存完整解析配置、生成场景、结果和遥测；
Hydra 另存命令行覆盖记录。wheel 内含相同配置，安装后也可以覆盖。

`run.keep_window_open=true` 只对交互 Viewer 生效：任务成功、失败或超过 `run.seconds` 后
都继续推进物理并保持窗口，直到用户手动关闭。headless 验收仍由 `stop_on_completion`
和运行时限决定何时退出。

抓取配置中的 `randomize_object` 默认开启；`object_xy_region` 定义按面积均匀采样的
椭圆形右臂可靠抓取区，当前覆盖
约 5×9 cm。`run.seed=null` 表示每次运行使用新随机序列；设置整数种子可复现物块位置。
`close_seconds` 控制同步 smoothstep 闭手，`min_close_fraction_before_lift` 控制稳定接触后最早
起抬时刻，`grip_preload_rad` 控制接触成立后的低振动夹持预紧；
`test_lift_height/test_lift_seconds` 控制连续试提，
`lift_height/lift_seconds` 控制无停顿衔接的正式抬升；环境层继续执行关节速度和加速度限制。

图形窗口均使用 Newton ViewerGL；腕部 RGB-D 图像默认固定显示在 ViewerGL 右下角，
设置 `run.camera_window=false` 可将其关闭。相机图像仍由 MuJoCo 离屏传感器生成，
用于 RGB-D 任务感知。`viewer.camera_overlay_width` 和
`viewer.camera_overlay_margin` 分别控制预览宽度与右下边距。

抓取默认使用眼在手上的标定链路：右腕关节前向运动学乘以
`perception.hand_eye` 固定外参，再将 RGB-D 点云转换到世界坐标。运行时不会读取
MuJoCo 相机全局位姿或物块全局位姿来生成抓取目标。重新验证仿真手眼外参可运行：

```bash
uv run python -m experiments.calibrate_hand_eye run.headless=true
```

`run.show_contacts=true` 为整机 ViewerGL 启动时启用接触，手部工具使用
`show_contacts=true`；也可在界面中切换。`simulation.contact_visualization` 的点半径、
法向长度和力箭头缩放用于原生 MuJoCo CPU；MuJoCo-Warp 使用 ViewerGL 原生缩放。

整机 ViewerGL 由 `viewer/default.yaml` 构建。`viewer.enabled=false` 或
`run.headless=true` 都会关闭窗口；显示刷新率默认继承 `simulation.render_hz`。
`viewer.camera_window` 和 `viewer.show_contacts` 默认分别继承原有的
`run.camera_window`、`run.show_contacts`，也可直接覆盖 viewer 配置。
`viewer.keys.reset`、`viewer.keys.open_hand`、`viewer.keys.close_hand` 使用 pyglet
键名；空格和 Escape 保留给暂停和关闭，不能重复绑定。

```bash
uv run python -m experiments.newton_grasp viewer.width=1000 viewer.height=800
uv run python -m experiments.newton_grasp viewer.keys.reset=X viewer.keys.open_hand=J viewer.keys.close_hand=K
uv run python -m experiments.newton_grasp viewer.enabled=false
```

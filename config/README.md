# 运行配置

所有入口使用 Hydra；不再使用 argparse 的 `--task`、`--headless` 等选项。
用 `key=value` 覆盖 YAML，用 `--cfg job --resolve` 查看最终配置，用 `--multirun` 批量运行。
不认识的字段会报错；不必用 `+` 绕过检查。

| 文件/目录 | 内容 |
| --- | --- |
| `config.yaml` | 整机公共入口、组合默认组、运行时长/界面/输出 |
| `standing_grasp.yaml` | 站立抓取入口，启用浮动基座、腿部 ONNX 策略和增量 IK |
| `switch.yaml` | 选择 switch 的实验入口 |
| `simulation/mujoco.yaml` | Newton 原生 MuJoCo CPU 后端、物理/控制/渲染频率、碰撞参数、CPU 接触标记尺寸、机器人 XML 路径、浮动基座和重力 |
| `controller/pd.yaml` | PD、关节限速、双臂初始姿态、手型、IK 和末端朝向 |
| `viewer/default.yaml` | 整机 ViewerGL 开关、尺寸、视角、刷新率、相机/接触显示和按键 |
| `task/grasp.yaml` | 观察、接近、闭指、试抬、抬升、保持及成功判据 |
| `task/switch.yaml` | ON/OFF 目标、按压路径、阶段时长和视觉确认 |
| `scene/grasp.yaml`、`scene/switch.yaml` | 场景 XML、传感器附件 XML、机器人初始位姿、相机分辨率、ViewerGL 地面颜色；switch 场景还配置双稳态机构 |
| `perception/rgbd.yaml` | 颜色、深度、平面拟合和开关状态识别参数 |
| `editor.yaml`、`task/hand.yaml` | 独立手编辑器启动选项、引用共享手部 PD 增益及闭指/抬升测试 |
| `model.yaml`、`export.yaml` | 官方 URDF 转换和整机 XML 导出的输入输出路径 |
| `verify.yaml` | 环境导入、接触、时序和重置的验收参数 |

几何、质量、惯量、关节、mimic 和碰撞掩码来自资产 XML；运行策略和可调参数来自
Hydra。场景生成器只装配 XML、挂载相机和应用配置，不在 Python 中创建桌子、物块
或开关。相对资产路径相对于包内 assets；输出路径相对于工作目录，绝对路径也可用。

默认物理 500 Hz、控制 50 Hz、界面 50 Hz，相机采样上限 20 Hz。任务每 20 ms 更新
关节目标，PD 力矩每个 2 ms 物理子步重新计算。整机的身体、手臂、手腕和手部 PD 增益从 `controller/pd.yaml` 读取，
站立模式下，12 个腿关节的 PD 增益由 ONNX 元数据覆盖；其余关节使用配置增益。
动作只包含身体和手部关节目标位置。编辑器和整机直接
共用 `controller.hand.kp/kd`；不能用逐关节增益覆盖成不同的手部值。修改频率时，物理频率必须是控制频率的整数倍。

`controller.initial_arm` 定义 grasp 和 switch 共用的双臂重置姿态。当前姿态左右镜像：
双掌位于胸前约 35 cm、横向 `±0.16 m`、高度约 `1.175 m`，掌面朝下；肘与掌处于同一高度。
任务规划从这个姿态开始，但后续仍可按各自状态机移动右臂。

右臂 IK 用手肘相对“肩—手连线”的有符号横向偏移直接判断姿态：正值为向机器人右侧
外展，负值为向内收。`controller.ik.elbow_outward_target` 是零空间优化的期望外展量，
`controller.ik.elbow_outward_weight` 控制雅各比步进的零空间姿态权重，
一次性 IK 重复使用同一雅各比步进，达到误差阈值、停滞或迭代上限即结束，不再使用 SLSQP；
`controller.ik.min_elbow_outward_offset` 是硬下限，会检查终点和整段关节插值路径。
默认期望为 0.10 m、硬下限为 0.02 m。

`simulation.robot.floating_base` 默认跟随 `controller.standing.enabled`，普通抓取仍使用固定基座。
`--config-name standing_grasp` 会打开骨盆 freejoint 并启用 50 Hz 腿部策略。
当前默认权重为 `assets/standing/policy.onnx`，来自 `h1_2_policy_8287_nominal`。
`controller.standing.model_path=null` 使用该内置副本；覆盖路径时须满足相同的
339 维观测、12 维动作及元数据接口。腿部默认角与 PD 从 ONNX 元数据读取，
双臂初始角来自 `standing_grasp.yaml` 的 `controller.initial_arm`。
`controller.standing.pelvis_height` 是站立抓取的重置高度，单位为米。
`simulation.gravity=[0.0,0.0,-9.81]` 同时应用于 grasp、switch 和独立手编辑器；
所有刚体的 `gravcomp` 为零；整机默认对双臂电机添加重力前馈。基座开关用于整机环境，独立手工具仍通过 mocap/weld
控制腕部轨迹，并在重力下模拟手指和物块。

```bash
uv run --extra newton --extra vision h1-workbench task=grasp run.headless=true run.seconds=1
uv run --extra newton --extra vision h1-workbench task=switch task.desired_on=false run.headless=true run.render_sensors=true
uv run h1-build-scene task=switch
uv run --extra newton --extra vision --with onnxruntime python -m experiments.newton_grasp --config-name standing_grasp
uv run h1-workbench task=switch --cfg job --resolve
uv run h1-workbench task=grasp run.camera_window=true run.show_contacts=true
uv run python scripts/hand_grasp_editor.py hand=left show_contacts=true
```

`task=switch` 自动选择 `scene/switch.yaml`；各任务的 `initial_site` 和 `initial_rotation`
配置控制器的初始观测姿态。开关初始状态默认与目标相反。
显式设置 `task.initial_angle` 可覆盖该规则；任务入口将计算出的初始角写入场景配置，环境只读取场景物理参数。`run.require_success=true` 会在任务未完成
或失败时返回非零退出状态。`run.seed` 可复现随机物块位置；
`run.episodes` 设置连续试验次数，每次试验完成或到达 `run.seconds` 后自动重置环境并
重新采样物块；`run.episode_pause` 是试验之间停留的墙钟秒数。`run.episodes=1` 时行为与
单次运行一致。`run.keep_window_open=true` 使图形窗口在最后一次试验完成或超时后
继续保留，直到手动关闭；已完成的其他试验会自动重置进入下一次。

抓取任务的物块采样由 `task/grasp.yaml` 控制：

| 键 | 含义 |
| --- | --- |
| `task.object_xy_region.shape` | `ellipse`（默认，去除机械臂难以稳定到达的矩形角点）或 `rectangle` |
| `task.object_xy_region.center` | 平面区域中心，默认 `[0.115, -0.29]` |
| `task.object_xy_region.half_extents` | 矩形的 x/y 半宽，默认 `[0.10, 0.09]` |
| `task.object_xy_region.radii` | `ellipse` 时的 x/y 半径，按面积均匀采样 |
| `task.randomize_object_yaw` | 是否采样物块朝向，默认 `true` |
| `task.object_yaw_range` | 竖直轴 yaw 采样范围（弧度），默认 `[-π, π]` |
| `task.object_sample_max_attempts` | 随机位置/yaw 没有通过手腕转角、IK、肘部和拇指路径预检时的最大重采样次数，默认 `50` |
| `task.grasp_poses` | 自动候选列表；每项可设 `path`、评分偏置和接近拇指 yaw，显式 `task.grasp_pose` 时忽略 |
| `task.pose_selection_position_weight` | 抓姿评分中腕部移动距离的权重（rad/m）；默认 `0.0`，仅记录距离、不参与选择 |
| `task.pose_selection_min_thumb_object_clearance` | 候选路径进入最终接触区前，张开拇指与物块的最小间距 |
| `task.symmetry_angle_deg` | 基准抓姿对称角，默认 `180` |
| `task.transit_tolerance` | `SAFE_LIFT` 传输点的位置容差，默认 `0.06` m |
| `task.transit_orientation_tolerance_deg` | 传输点朝向容差，默认 `75`° |

每次运行保存完整解析配置、生成场景、结果和遥测；
Hydra 另存命令行覆盖记录。wheel 内含相同配置，安装后也可以覆盖。

图形窗口均使用 Newton ViewerGL；腕部 RGB-D 图像默认固定显示在 ViewerGL 右下角，
设置 `run.camera_window=false` 可将其关闭。相机图像仍由 MuJoCo 离屏传感器生成，
用于 RGB-D 任务感知。`viewer.camera_overlay_width` 和 `viewer.camera_overlay_margin`
分别控制预览宽度与右下边距。

腕部相机的内参与手眼外参标定在 `perception/rgbd.yaml` 的 `camera`、`hand_eye` 块中。
相机挂在左右手掌根节点 `left_base_link` / `right_base_link` 上。默认 ROS 仿真配置
`perception.pose_tracker.use_mujoco_camera_pose=false` 使用机器人 FK 和
`perception.hand_eye_optical` 中的实机标定结果，直接组合 FoundationPose 光学坐标位姿。
设为 `true` 时使用渲染相机位姿作为仿真诊断路径，先转换到光学坐标再组合。
`perception.hand_eye` 保留等价的 MuJoCo 相机外参，供本地 RGB-D 和观察点计算使用。
重新验证仿真手眼外参可运行：

```bash
uv run python -m scripts.calibration.calibrate_hand_eye run.headless=true
```

`viewer.show_camera_frustums`（默认 `true`）在两台腕部相机处按当前位姿实时绘制
FOV 视锥线框：四个角边长 0.12 m，绿色为右手相机、橙色为左手相机，并带一条指向
光轴的短线。视锥只由查看器生成，不属于物理模型，不影响碰撞与动力学。

`task.initialize_at_target_source` 选择抓取几何的目标定位来源：`sim`（默认，读仿真物块位姿）
或 `vision`。启用 `perception.pose_tracker.enabled=true` 时，视觉位姿由 FoundationPose
ROS 服务提供；否则使用本地 RGB-D 估计器。视觉规划不会读取仿真物块的位置或四元数；
仿真真值仅保留用于随机生成场景和最终成功率评估。`last_run.json` 中的
`localization_source` 与 `planning_object_position/quaternion` 会明确记录实际规划输入。

`run.show_contacts=true` 为整机 ViewerGL 启动时启用接触，手部工具使用
`show_contacts=true`；也可在界面中切换。`simulation.contact_visualization` 的点半径、
法向长度和力箭头缩放用于原生 MuJoCo CPU；MuJoCo-Warp 使用 ViewerGL 原生缩放。

整机 ViewerGL 由 `viewer/default.yaml` 构建。`viewer.enabled=false` 或
`run.headless=true` 都会关闭窗口；显示刷新率默认继承 `simulation.render_hz`。
`viewer.camera_window` 和 `viewer.show_contacts` 默认分别继承原有的
`run.camera_window`、`run.show_contacts`，也可直接覆盖 viewer 配置。
`viewer.keys.reset`、`viewer.keys.open_hand`、`viewer.keys.close_hand` 使用 pyglet
键名；空格和 Escape 保留给暂停和关闭，不能重复绑定。

`run.render_sensors=null` 根据是否显示窗口自动决定：窗口模式启用传感器，无窗口模式关闭。
依赖视觉的无窗口任务应显式设置 `run.render_sensors=true`，需要可用的离屏图形上下文。
`run.capture.video=true` 保存 `video.mp4`，`run.capture.final_frame=true` 保存 `final.png`，
`run.capture.stage_frames=true` 在 `frames/` 保存任务阶段变化时的截图；这些功能按需启用
Newton ViewerGL 无窗口渲染。`run.capture.fps` 不得超过控制频率；宽高须为正偶数。
总览视角由场景配置 `config/scene/<task>.yaml` 的 `viewer_camera_focus`、
`viewer_camera_direction` 和 `viewer_camera_distance` 描述，并由工作台解析成
`viewer.camera_position`、`viewer.camera_lookat` 的绝对值，窗口、录制和截帧共用该视角；
它反映的是启动时的取景，不是交互窗口实时调整后的视角。`config/viewer/default.yaml`
仅保留这两个绝对坐标作为兜底，实际值来自场景。
`run.snapshot=true` 单独保存 MuJoCo 腕部 RGB-D 相机的 `wrist.png`。

```bash
uv run python -m experiments.newton_grasp viewer.width=1000 viewer.height=800
uv run python -m experiments.newton_grasp viewer.keys.reset=X viewer.keys.open_hand=J viewer.keys.close_hand=K
uv run python -m experiments.newton_grasp viewer.enabled=false
```

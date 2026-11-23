# 仿真运行手册

固定下半身的批量主入口是 fixed_grasp_foundationpose。它先用 cuRobo
为物块上方和闭手点分别求解，每点最多返回 32 个候选，并检查下降、
试提和抬升路径。当全部 cuRobo 候选未通过时，用同一次视觉观测重新
尝试 MuJoCo IK。物块在每轮只摆放一次。闭手等阶段失败后可重新观察
并抓一次，仍计在同一轮里，分母不增加。

standing_grasp 是单独的浮动底座和腿部策略实验。当前 cuRobo 构型执行
适用于固定下半身。下面的批量主命令、回退策略和已验证的成功率均指
固定下半身。涉及站立测试时请使用末尾的站立命令并单独记录结果。

## 终端 A · 启动 FoundationPose

```bash
cd /home/lnln/pose_tracker_ros2
source .pixi/envs/default/setup.bash
source install/setup.bash
export PATH="$PWD/.pixi/envs/default/bin:$PATH"
export ROS_DOMAIN_ID=25 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset ROS_LOCALHOST_ONLY
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/h1-ros-logs-$UID}"
export POSE_TRACKER_SAM2_COMPILED=0
```

```bash
ros2 launch pose_tracker_bringup tracker.launch.py \
  image:=/newton/wrist/image \
  depth:=/newton/wrist/depth \
  camera_info:=/newton/wrist/camera_info
```

等 pose_tracker 和 segmenter 都显示 ready，保持终端 A 运行。
同一个 ROS 域和话题上一次只运行一个 Newton 抓取进程。

## 终端 B · 初始化 Newton 和 cuRobo

```bash
cd /home/lnln/sim/newton_h1_2_scene
source .pixi/envs/default/setup.bash
source ros_ws/install/setup.bash
export PATH="$PWD/.pixi/envs/default/bin:$PATH"
export PYTHONPATH="$PWD:$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=25 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset ROS_LOCALHOST_ONLY
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/h1-ros-logs-$UID}"
```

保留 PYTHONPATH。否则 Python 可能加载 Pixi 环境里已安装的旧版本。
Newton 在 Pixi 环境运行。cuRobo 默认由
/home/lnln/miniconda3/envs/Newton/bin/python 子进程执行，不必在这里激活
Conda。安装在其他位置时，先 export CUROBO_PYTHON=/绝对路径/bin/python。
若报 CUDA、导入或子进程错误，先检查 GPU 和 cuRobo 环境。MuJoCo 回退
针对没有通过预检的抓取候选，依赖或运行时错误需要单独处理。

## 有窗口 · 先跑一轮看动作

```bash
OUT="outputs/fp_hybrid_visual_$(date +%Y%m%d_%H%M%S)"
.pixi/envs/default/bin/python -u -m experiments.newton_grasp \
  --config-name fixed_grasp_foundationpose \
  task.randomize_object=false run.episodes=1 \
  run.headless=false run.realtime=true run.keep_window_open=true \
  run.show_contacts=true run.capture.stage_frames=true run.capture.final_frame=true \
  "run.output_dir=$OUT"
```

空格暂停或继续，Esc 关闭窗口。结束时默认停在末帧。多轮有窗口运行
可改 run.episodes=5，前四轮自动切换，第五轮后保留窗口。希望窗口
自动关闭则设 run.keep_window_open=false。正式统计时不要按 R 重置；
它会改变实际看到的尝试序列。

## 大批次 · 推荐不打开窗口

```bash
OUT="outputs/fp_hybrid_seed2026_n100_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
set -o pipefail
.pixi/envs/default/bin/python -u -m experiments.newton_grasp \
  --config-name fixed_grasp_foundationpose \
  task.randomize_object=true run.seed=1 run.episodes=50 \
  run.headless=true run.render_sensors=true run.realtime=false \
  run.keep_window_open=false run.episode_pause=0 \
  "run.output_dir=$OUT" 2>&1 | tee "$OUT/console.log"
```

批量先改成 run.episodes=5 确认视觉和 GPU 正常，再开启长任务。每批用
不同的 OUT。无窗口时仍要保留 run.render_sensors=true，否则
FoundationPose 收不到腕部 RGB-D。首次 cuRobo 求解可能等待 CUDA
初始化，后续轮次复用同一个 CUDA 子进程。默认关闭录屏和截图以省时间、
磁盘。大量实验可分成若干批次、使用不同 seed 并单独留档。

常用选项
  run.episodes=N              每批计划轮数。
  run.seconds=120             每轮仿真时间上限，包括视觉、抓取和重试。
  run.seed=2026               固定仿真摆放的随机序列。在线估计仍可能波动。
  task.randomize_object=false 每轮都使用场景默认摆放，适合演示或回归。
  task.randomize_object=true  每轮开始随机摆放一次。默认采样 XY 椭圆，
                             并随机物块绕竖轴的朝向。
  task.randomize_object_yaw=false  固定物块朝向，仍可随机 XY。
  task.vision_grasp_retries=0  关闭失败后的重新观察和抓取。
  run.log_hz=10               调整逐步 CSV 的记录频率。
  run.capture.video=true      录制画面。可搭配 run.capture.fps=25。
  run.capture.stage_frames=true 保存阶段切换截图。
  run.capture.final_frame=true  保存最后一帧。
  run.camera_window=false     有窗口时隐藏腕部相机画面，视觉计算继续运行。

做对照时同一 seed、轮数、摆放范围和时限，使用不同 OUT。仅 cuRobo
加 task.curobo_preflight_fallback=false。仅 MuJoCo IK 加
task.curobo_elbow_path=false。两组都保留 task.resample_infeasible_object=false。
run.require_success=true 只会在全批没有任何成功时返回错误；统计成功率请
读结果文件。

## 结果在哪里、怎么读

默认目录为
/home/lnln/sim/newton_h1_2_scene/outputs/fixed_grasp_foundationpose/
设置 run.output_dir 后以该选项为准。上面的大批次命令还保存完整控制台。

  config.yaml             实际生效的配置，包括求解器、seed 和轮数。
  scene/scene.xml         本批仿真使用的场景模型。
  console.log             使用 tee 时生成，包含每轮成功、失败原因和阶段。
  hydra/                  模块启动时的 Hydra 日志目录。
  episodes.jsonl          逐轮追加，每行一条完成轮次。固定下半身主预设
                          默认开启；中断后可读已完成轮次，不自动续跑。
  episodes.json           正常收尾后的逐轮 JSON 数组。
  last_run.json           最后一轮明细，加上整批 episodes、成功数、
                          超时数和 success_rate。提前关闭时 success_rate
                          的分母仍是计划轮数；实际完成数见 episodes_run。
  telemetry.csv           正常收尾时输出。每行是某轮某仿真时刻的阶段、
                          物块 XYZ、手物接触数和最大电机力矩。
  final.png、frames/、video.mp4
                          按 capture 选项生成。第 2 轮起文件和目录带
                          episode_002_ 等前缀。

逐轮结果优先看 success、reason、stage、timed_out 和 lift_height_m。
planning_observation_source=foundationpose 表明这一轮接受了在线视觉位姿。
initial_object_position、initial_object_quaternion 是初始摆放；
planning_object_position、planning_object_quaternion 是视觉规划输入；
object_sample_attempts=1 表明该轮只摆放了一次。
grasp_ik_backend 是最后选中抓姿的求解器；curobo_fallback_events 是回退
发生的时刻；curobo_paths_executed 记录请求执行的 cuRobo 关节目标阶段与
规划误差。两类日志配合 success 看。grasp_candidate_diagnostics 可查
模板、对称分支、位置和角度误差、路径间隙。vision_retry_events 与
test_lift_diagnostics 用于定位重新观察和试提失败。

批量运行时，可以在另一个终端到同一工作目录，使用下面的命令查看当前
已完成比例。将路径换成本次 OUT。正常结束也可直接读 last_run.json。

```bash
python - /实际输出目录/episodes.jsonl <<'PY'
import json
import sys
with open(sys.argv[1], encoding="utf-8") as stream:
    rows = [json.loads(line) for line in stream if line.endswith("\n") and line.strip()]
successes = sum(row["success"] for row in rows)
print(f"已完成 {len(rows)} 轮，成功 {successes} 轮")
if rows:
    print(f"已完成轮次成功率 {successes / len(rows):.1%}")
for row in rows:
    if not row["success"]:
        print(row["episode"], row["stage"], row["reason"])
PY
```

## 站立抓取 · 当前 model_8287_nominal 策略

站立入口为 standing_grasp，默认加载项目内
src/h1_2_wbc/assets/standing/policy.onnx，来源为 h1_2_policy_8287_nominal。
无需外部策略目录。模型接口为 339 维观测、12 维腿部动作、50 Hz，
包含上一动作、相位和上半身跟踪信号；默认腿角与腿部 PD 从 ONNX 元数据读取。
双腿默认角均为 [0,-0.4,0,0.7,-0.45,0] rad，依次为髋 yaw、pitch、roll、
膝、踝 pitch、roll。模型初始化、相对腿角观测和动作偏置使用同一组值。

右臂采用整机实测状态的 MuJoCo 增量 IK，随浮动基座实时更新世界系目标，
不使用固定基座专用的 cuRobo 关节路径执行。左臂保持 controller.initial_arm，
由 task.hold_left_arm_at_initial=true 启用。固定下半身入口不调用腿策略。
开始抬右臂前至少等待 2 s，并要求基座平移速度低于 0.05 m/s。

使用同一套终端 A 和 B 环境，可视化观察一轮：

```bash
OUT="outputs/standing_8287_visual_$(date +%Y%m%d_%H%M%S)"
.pixi/envs/default/bin/python -u -m experiments.newton_grasp \
  --config-name standing_grasp \
  task.initialize_at_target_source=vision perception.pose_tracker.enabled=true \
  task.resample_infeasible_object=false task.randomize_object=false \
  run.headless=false run.render_sensors=true run.episodes=1 run.seconds=120 \
  "run.output_dir=$OUT"
```

无窗口随机摆放运行 50 轮：

```bash
OUT="outputs/standing_8287_n50_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
set -o pipefail
.pixi/envs/default/bin/python -u -m experiments.newton_grasp \
  --config-name standing_grasp \
  task.initialize_at_target_source=vision perception.pose_tracker.enabled=true \
  task.resample_infeasible_object=false task.randomize_object=true \
  run.headless=true run.render_sensors=true run.realtime=false \
  run.keep_window_open=false run.episode_pause=0 \
  run.episodes=50 run.seconds=120 run.seed=2026 \
  "run.output_dir=$OUT" 2>&1 | tee "$OUT/console.log"
```

轮数由 run.episodes 设置；可视化随机摆放加 task.randomize_object=true。
无窗口也保留 run.render_sensors=true，供 FoundationPose 获取图像。
输出目录名不决定加载哪个模型；controller.standing.model_path=null
使用内置权重。更换策略可指定 controller.standing.model_path=/绝对路径/策略.onnx，
但必须满足相同的观测布局、关节顺序及元数据接口，不能仅凭输入维度判断兼容。
结果文件含义见第五节。站立与固定下半身的成功率分开统计。

## 站立初始位置、观察和下降参数

下列参数来自 config/standing_grasp.yaml，修改配置后以本次输出 config.yaml 为准。
骨盆初始 X=-0.50 m、高度 0.9895 m；桌面近边 X=-0.05 m，
初始水平间距 0.45 m。固定下半身的对应间距为 0.30 m。
站稳后实际间距随策略与动力学变化，不沿用旧策略测得的站位。
task.base_reposition.enabled=false，默认给腿策略零速度指令，浮动底座仍会漂移。

相机世界位置为 [-0.25,-0.29,1.20] m，看向 [0.115,-0.29,0.955] m，
从机器人一侧朝桌子斜看。look_at 非空时自动计算观察旋转；
vision_camera_rotation 仅在清空 look_at 后使用。物块靠近桌边时，
仍需观察手部是否碰到物块，不能把规划间隙当作物理接触保证。

上方路点高于抓取点 0.12 m，下降时间 4 s，增量 IK 阻尼为 0.05。
右肘外扩硬下限为 18 mm。候选允许向外转手 25 度，不设初始手腕
相对转角硬门槛；优先检查 12 mm 手物间隙，全部失败时尝试 8 mm。
执行时检查手臂与桌面/物块的 5 mm 命令路径间隙，不能继续时报告失败。
最终闭手高度由视觉物块位姿、模板和配置偏移确定。
命令路径检查不能保证下一物理步无碰撞，仍需检查实际接触与基座漂移。

## 模型来源和验证范围

模型来源、观测分段和动作缩放见 src/h1_2_wbc/assets/standing/README.md；
加载与控制调用关系见 docs/architecture.md。metadata.json 和
policy_model_8287.yaml 保留模型的原始导出记录。

8287 权重已使用附带推理向量校验；站立及抓取表现应在当前配置下独立复测。
抓取成功率以本次输出的逐轮结果为准；旧策略和旧观察姿态的验证结论
不作为当前模型的成功率。统计时同时记录模型版本、seed、轮数及实际生效配置。

## FoundationPose 通信与定位约定

Newton 与识别器通过 ROS 2 DDS 通信，不通过中间 JSON 文件传递实时位姿。
`grasp_poses/` 下的 JSON 是抓姿模板；`pose_debug_*/pose.json` 等是诊断输出。
两个终端使用各自的环境，不在同一终端混合激活控制和识别环境。

```text
Newton 腕部 RGB-D → /newton/wrist/image、depth、camera_info
    → FoundationPose/SAM2 → /pose_tracker/object_poses
    → PoseTrackerBridge 按图像时间匹配 FK → 世界系目标 → 抓取任务
```

运行器管理 ROS wrapper 的生命周期。通过
`/pose_tracker/tracker_services/get_object_pose` 获取可信位姿；任务结束或重置时
调用 `/pose_tracker/tracker_services/reset` 清理跟踪状态。
修改识别器代码后需重启 launch，确保 tracker_services 节点存在。
图像发布和订阅的 QoS 必须兼容；当前图像接收使用 reliable。

`planning_observation_source=foundationpose` 表示规划使用在线视觉。
`localization_initial_position_error_m` 仅用于结果评估，不反馈给规划器。
`upright_symmetric_cuboid` 仅适用于上下表面等价的均匀长方体，选择向上的等价姿态。
`reject_non_upright` 默认关闭，避免把真实被碰倒的物体误判为估计错误；仅确认物体直立
时才启用。重采集需要不同图像时间戳，不以重复消息充当独立测量。

查看联调状态：

```bash
ros2 node list
ros2 topic hz /pose_tracker/object_poses
ros2 topic echo /pose_tracker/object_poses --once
nvidia-smi
```

正常运行应看到 tracker 与 segmenter 就绪，以及控制端接受标定后的物块位姿。
无窗口视觉实验仍需 `run.render_sensors=true`。关闭终端或遇到错误后先确认具体进程，
不要用宽泛进程名终止其他任务。

依赖改变时使用 `scripts/setup_newton_ros_humble.sh` 和识别仓库相应安装脚本。
不要对 ROS Pixi 环境执行会移除 Conda ROS 包的精确 `uv sync`。
纸盒几何与专用抓姿见 [纸盒配置](paperbox_grasp.md)，独立手编辑见 [手部调姿](hand_grasp.md)。

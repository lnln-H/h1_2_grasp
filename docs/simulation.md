# 仿真启动

当前站立策略为 `h1_2_policy_15919_nominal`（`model_15919.pt` 导出）；仿真和真机共同使用项目内 `src/h1_2_wbc/assets/standing/policy_model_15919.onnx`，真机绑定配置为同目录 `policy_model_15919.yaml`。输入339维、输出12腿关节、50 Hz，启动命令不变。

仿真保持原有 profile 与参数，不加载 `realworld/grasp/tuning.yaml`，不受真机微调影响。

仿真不使用额外抓姿位置微调：`grasp_object_x_retreat_m`、`above_object_x_retreat_m`、`grasp_face_approach_m`、`grasp_height_offset_m` 均为 0，两模板 `world_position_offset_m` 均为 `[0,0,0]`。最终抓取位直接由纸盒位姿和保存抓姿计算；预抓取只保留常规垂直抬高，不再向后退。已经运行的仿真需重新启动加载这些值。

使用两个终端：先启动 FoundationPose，再启动仿真。
两边均使用 ROS domain 25、本机通信，不需要启动真机 bridge 或实物相机。

## 1. 终端 A：启动 FoundationPose

```bash
cd /home/lnln/pose_tracker_ros2
source .pixi/envs/default/setup.bash
source install/local_setup.bash
export PATH="$PWD/.pixi/envs/default/bin:$PATH"
export ROS_DOMAIN_ID=25 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOG_DIR=/tmp/h1-sim-tracker-logs
export POSE_TRACKER_SAM2_COMPILED=0
unset CYCLONEDDS_URI

ros2 launch pose_tracker_bringup tracker.launch.py \
  image:=/newton/wrist/image \
  depth:=/newton/wrist/depth \
  camera_info:=/newton/wrist/camera_info \
  manual_prompt:=false
```

等待模型加载完成，保持终端 A 运行。仿真会自动注册物体并提交初始识别框。

## 2. 固定骨盆抓取（终端 B）

骨盆固定在场景中，不启用腿部站立策略。使用新 IK 与 FoundationPose，固定腰部。先启动第1节的终端 A，再运行本节命令。

```bash
cd /home/lnln/sim/newton_h1_2_scene
source scripts/activate_newton_ros.sh
export ROS_DOMAIN_ID=25 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOG_DIR=/tmp/h1-sim-newton-logs
unset CYCLONEDDS_URI

OUT="outputs/fp_fixed_pelvis_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
set -o pipefail
python -u -m experiments.newton_grasp \
  --config-name paperbox_upper_body_foundationpose \
  controller.standing.enabled=false simulation.robot.floating_base=false \
  controller.ik.method=solve_then_interpolate \
  controller.ik.allow_waist=false \
  task.randomize_object=true task.randomize_object_yaw=true \
  task.execute_unconverged_ik=false task.resample_infeasible_object=false \
  task.vision_grasp_retries=1 \
  run.seed=2 run.episodes=1 run.seconds=120 \
  run.headless=false run.render_sensors=true run.realtime=true \
  run.keep_window_open=true run.show_contacts=true \
  run.capture.stage_frames=true run.capture.final_frame=true \
  run.checkpoint_each_episode=true run.episode_pause=0 \
  "run.output_dir=$OUT" 2>&1 | tee "$OUT/console.log"
```

## 3. 站立抓取／浮动骨盆（终端 B）

骨盆不固定，启用腿部策略维持站立；手臂继续使用新 IK 与 FoundationPose，腰部固定。先启动第1节的终端 A，再运行本节命令。与第2节二选一，不要同时运行两个仿真。

```bash
cd /home/lnln/sim/newton_h1_2_scene
source scripts/activate_newton_ros.sh
export ROS_DOMAIN_ID=25 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOG_DIR=/tmp/h1-sim-newton-logs
unset CYCLONEDDS_URI

OUT="outputs/fp_standing_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
set -o pipefail
python -u -m experiments.newton_grasp \
  --config-name paperbox_upper_body_foundationpose \
  controller.standing.enabled=true simulation.robot.floating_base=true \
  controller.ik.method=solve_then_interpolate \
  controller.ik.allow_waist=false \
  task.randomize_object=true task.randomize_object_yaw=true \
  task.execute_unconverged_ik=false task.resample_infeasible_object=false \
  task.vision_grasp_retries=1 \
  run.seed=2 run.episodes=1 run.seconds=120 \
  run.headless=false run.render_sensors=true run.realtime=true \
  run.keep_window_open=true run.show_contacts=true \
  run.capture.stage_frames=true run.capture.final_frame=true \
  run.checkpoint_each_episode=true run.episode_pause=0 \
  "run.output_dir=$OUT" 2>&1 | tee "$OUT/console.log"
```

## 4. 两种模式共用的参数

按需要修改启动参数：

- `run.episodes`：运行轮数。
- `run.headless=false`：显示窗口；`true`：无窗口。
- `run.realtime=true`：实时运行；`false`：不限实时速度。
- `run.keep_window_open=true`：结束后保留窗口。
- `task.randomize_object`、`task.randomize_object_yaw`：是否随机位置、朝向。
- `controller.ik.method=cartesian_interpolate`：任务空间插补；`solve_then_interpolate`：关节空间插补。
- `controller.ik.allow_waist=false`：固定腰部、右臂7关节求解；改为 `true` 可让腰部参与 IK。

仿真配置入口仍为 [paperbox_upper_body_foundationpose.yaml](../config/paperbox_upper_body_foundationpose.yaml) 及其基础配置，不加载真机 `realworld/grasp/tuning.yaml`。两端共用抓姿选择和任务代码；命令中的显式参数只覆盖仿真实验。上面的命令使用严格 IK；仿真保留3 mm物块间隙检查和接触验证，关闭绕行重规划（`task.object_replanning.enabled=false`）。原定路径不满足间隙规则时直接报告阻挡，不再搜索替代路径。

保持 `run.render_sensors=true`。输出目录为 `$OUT`。

## 5. 结束运行

有窗口时空格暂停、Esc 关闭；无窗口时可在终端 B 按 Ctrl+C。
仿真结束后，在终端 A 按 Ctrl+C 关闭识别程序。


观察时若切换到 `thumb_folded` 并取得有效物体位姿，先进入 `VISION_OPEN_THUMB`：保持当前手臂位置，将 `right_thumb_2_joint` 屈曲目标恢复到张开下限，拇指转向保持原值。按当前屈曲量和手指指令限速计算张开等待时间，另加0.1 s，再执行胸前/准备位（若启用）及抓取接近。原本张开手型直接进入原流程。两端共用阶段逻辑；真机把归一化限速换算成该关节rad/s，仍不等待手指反馈检测。


纸盒候选现在每个模板生成4种物体局部对称变换：Z轴0°（原姿态）、Z轴180°、X轴180°、Y轴180°，两组模板共8个。`task.symmetry_flip_axes=[x,y]` 控制新增分支；设置为空列表可恢复仅Z轴候选。X/Y旋转同时作用于保存的物体局部抓取位置和手掌旋转，从物体+Z侧生成−Z侧抓取；不增加90°换尺寸面候选。真机和仿真共用生成与评分代码，继续按收敛、超限量、总评分排序，平腕模板偏好不变。日志标记 `symmetry_axis=x/y/z` 和角度；仿真结果新增 `object_grasp_symmetry_axis/degrees`，旧 `object_z_symmetry_degrees` 对X/Y分支留空，避免误标。

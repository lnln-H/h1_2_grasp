# 抓取姿态示教

示教入口是 PC3 `H1_CONTROL_MODE=teach`，通过 `H1_TASK_DIR` 选择任务；`pc3.launch.py` 调用 `run.sh --pose-debug --execute --task-dir ...`。示教继承站立与身体发送门控，不创建或执行共同 `GraspTask`，不会执行下降、闭手或抬升。当前实现只支持抓取任务；新增物体使用新任务目录及对应资产，而不是新增运控模式。

## 操作和记录

PC3 的第二个终端需设置与 launch 相同的环境；`conda activate` 本身不会设置 `H1_ROS_ENV`。以下网卡和路径是现场默认值，若 launch 使用了覆盖参数则改为相同的值：

```bash
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate h1_control
export H1_ROS_ENV=/home/unitree/miniforge3/envs/h1_control
export CONDA_TOOLCHAIN_HOST=aarch64-conda-linux-gnu
export H1_BRIDGE_WORKSPACE=/home/unitree/humanoid_bridge_ws
export H1_POSE_TRACKER_WORKSPACE=/home/unitree/pose_tracker_ros2
export UNITREE_NETWORK_INTERFACE=eth10 ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth10"/></Interfaces></General></Domain></CycloneDDS>'
```

1. 按 [启动文档](../deployment/DAILY_STARTUP_TMUX.md) 启动两机和 Laptop，选择目标任务，完成接管、默认位和站立策略使能。
2. 程序将右臂限速移到任务配置的观察位；右拇指转向目标为 0 rad、屈曲目标为 0.5864 rad，其余手指张开。身体和手反馈新鲜并等待 0.5 s 后发起本轮识别。手部直接发送目标，等待不代表实测到位。Laptop 按窗口提示框选，操作员检查 FoundationPose 结果后在 PC3 第二终端执行 `bash /home/unitree/sim/newton_h1_2_scene/realworld/grasp/run.sh --pose-debug --save-object`。服务检查当前候选位姿、反馈和时序后记录，并显示“物体位置已记录”；识别不会自动记录。
3. 保持物体与支撑右脚不动，按住 `L2+Y` 至少 0.5 s，双臂进入 Kp=0 的柔顺示教，保留阻尼和有效反馈下的重力前馈；腿继续站立，手保持张开。松键后使用新鲜实测角恢复保持。
4. 移动到预抓取位并松键，在第二终端调用 `bash .../grasp/run.sh --pose-debug --save-pregrasp`；同一轮观察下再示教抓取位并调用 `--save-grasp`。这两个命令只发送服务请求，不启动第二个控制器；输出任务由正在运行的示教进程决定。
5. `X` 重新观察并清除本轮已保存姿态对，`B` 停止观察并保持；物体或支撑脚移动后必须重新观察并再次调用 `--save-object`。停控仍使用控制组合键。

物体记录要求当前观察有效、遥控/身体/手反馈新鲜、命令所有权有效，位姿通过已有 frame、请求代次、跟踪可信度和工作空间检查，并在服务调用时检查图像年龄、关节时间差和有限数。人工判断不能绕过这些检查。姿态保存需要先记录物体并松开示教键。示教入口的实测数值校验与正常抓取不同：不以实测关节限位、双臂速度或手型误差阻止记录，发送端的限位、限速和非法数值处理仍在。反馈过期时不使用过期重力前馈恢复 PD。

保存物体后会结束本轮框选并清除实时视觉候选；成功日志和后续姿态示教使用已冻结的物体参考。若保存命令超时，应先检查运行中示教终端及文件状态，不能仅凭超时判断是否写入。

## 调整并保存观察位

按日常启动流程以 `teach` 模式和目标任务目录启动 PC3，并使能站立策略。按住 `L2+Y` 至少 0.5 秒，现场人员扶持并缓慢调整双臂；调整右臂到希望的观察姿态后松开按键，等待保持稳定。在已按上文配置环境的 PC3 第二终端执行：

```bash
bash /home/unitree/sim/newton_h1_2_scene/realworld/grasp/run.sh --pose-debug --save-observation
```

服务保存新鲜实测右臂七关节到运行中任务的 `tuning_taught.yaml`，保留其他示教覆盖；不需要先记录物体。保存要求站立策略运行、遥控和身体/手反馈新鲜、命令所有权有效、松开示教键，且关节值有限并在模型限位内。成功后当前示教进程按 `X` 会使用新观察位重新观察，并清除本轮物体和抓姿记录；确认路径和视野后再记录物体、预抓取及抓取位。正常抓取进程需重启才能加载覆盖。观察位也用于抓取收尾，须确认来回路径；头部相机不会因右臂移动而转向。保存和离线检查不证明现场到位或路径安全。

## 文件和坐标

观察记录和 `pregrasp_*.json` / `grasp_*.json` 保存在任务目录 `taught/`。物体参考通过右脚固定，再以保存时实测腿部 FK 转回骨盆系；各姿态保存 `T_object_wrist = inverse(T_pelvis_object) @ T_pelvis_wrist`，以及手型和捕获记录。物体或支撑脚移动无法自动检测。

同一轮的两种姿态均保存后，生成 `pair_*.json`，再原子更新该任务的 `tuning_taught.yaml`；只保存一个不会激活不完整的对。新姿态对以同一局部对称变换生成候选。当前示教只示教手臂，闭手目标沿用已有模板/任务显式目标；首次无模板时需要六个明确闭手关节值。完成后退出示教，按启动文档以同一目录启动 `grasp`。捕获保留了来源路径；运行姿态以当前任务覆盖文件为准。

# 抓取姿态示教

## 终端 3｜PC3 启动示教

按[日常启动文档](../deployment/DAILY_STARTUP_TMUX.md)完成对时和 PC5 启动。在终端 3 设置好任务、相机和策略后，启动前将模式改为 `teach`。

```bash
export H1_CONTROL_MODE=teach
ros2 launch /home/unitree/sim/newton_h1_2_scene/realworld/deployment/pc3.launch.py policy:="$H1_STANDING_POLICY"
```

已启动示教可跳过上面的命令。打开 Laptop 终端 4 可视化和终端 5 框选窗口。

1. 按 `L2+R2`，等待接管确认。
2. 按 `L2+START`，等待默认姿态过渡结束。
3. 按 `L1+R1+A` 启用站立策略。所选抓取侧手臂自动移向观察位，双手发送张开目标。

## 终端 6｜另开 PC3 终端保存姿态

```bash
ssh unitree@192.168.123.163
```

登录后加载环境。网卡和路径与终端 3 保持一致。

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
cd /home/unitree/sim/newton_h1_2_scene
```

以下命令逐步执行，保存到终端 3 所选的任务目录。无需再启动运控。

**① 记录物体**

保存时不限制图像年龄，仍检查未来时间戳和关节时间匹配。若物体或支撑脚已移动，按 `X` 重新观察。

首次观察在 Laptop 拖框并确认。检查可视化中的物体位姿，确认正确后执行

```bash
bash realworld/grasp/run.sh --pose-debug --save-object
```

看到“物体位置已记录”后继续。**保持物体和支撑右脚不动**，程序会以右脚为参考固定本轮物体位姿。

**② 保存预抓取位**

扶稳双臂，按住 `L2+Y` 至少 0.5 秒进入柔顺示教。缓慢移到预抓取位，松键并等手臂稳定后执行

```bash
bash realworld/grasp/run.sh --pose-debug --save-pregrasp
```

**③ 保存抓取位**

再次按住 `L2+Y` 至少 0.5 秒，移到抓取位，松键并等手臂稳定后执行

```bash
bash realworld/grasp/run.sh --pose-debug --save-grasp
```

同一轮两个姿态都保存成功后，任务目录的 `taught/` 下会生成 `pair_*.json`，并更新 `tuning_taught.yaml`。只保存一个姿态不会启用新抓姿。示教只记录手臂，闭手目标沿用任务模板。首次无模板时需配置六个闭手关节值。

## 可选｜调整观察位

无需先记录物体。按住 `L2+Y` 至少 0.5 秒，扶稳双臂并调整所选抓取侧手臂。松键保持稳定后，在终端 6 执行

```bash
bash realworld/grasp/run.sh --pose-debug --save-observation
```

保存后按 `X` 使用新观察位，确认视野和往返路径后从第 ① 步开始。收尾也会经过该位置。调整手臂时头部相机朝向保持不变。

## 重做和停控

- `X` 重新观察，清除本轮物体和姿态记录。物体或支撑脚移动后，从第 ① 步重做。
- `B` 停止观察并保持手臂。保存超时先检查终端 3 日志和任务文件。
- 保存前松开示教键，确认遥控、身体和手部反馈正常；保存后现场核对实际姿态和路径。
- 按[停控和关机步骤](../deployment/DAILY_STARTUP_TMUX.md#停控和关机)停控并退出 PC3 旧进程。切换抓取时保留同一个 `H1_TASK_DIR`，将 `H1_CONTROL_MODE` 改为 `grasp` 后重新启动。

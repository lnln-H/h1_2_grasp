# PC5 建图和自动重定位

只在 PC5 运行。沿用 [日常启停](../deployment/DAILY_STARTUP_TMUX.md) 的对时、网卡和 tmux 流程。PC3 和 Laptop 无需同步文件。此功能只输出雷达位姿，不接管行走。

## PC5 已部署环境

PC5 的 `~/lio_mid360_ws/src` 只包含 [上游 51f4443](https://github.com/Haoqingtianxia1997/LIO_MID360_SLAM/tree/51f44436c65793322ffab13095c597c7bb348589) 的 autorccar_interfaces 和 LIO-SAM_MID360_ROS2。复用 pose_tracker、RoboStack Humble 和 `~/sensor_py312_ws` 里的 Livox 驱动。额外的 ARM64 依赖（含 GTSAM 4.2.0、TF2、消息包和 ros2service）在 `~/lio_mid360_ws/deps`，安装包、来源和校验值在 `pkgs/`。不要单独激活 deps。

需要重编时，在 PC5 执行 `bash ~/lio_mid360_ws/build_lio.sh`。更新项目时同步 `realworld/localization/`、`realworld/deployment/pc5_{drivers,slam}.launch.py`，并将 `realworld/deployment/pc5.sh` 同步到实际的 `~/h1_deployment/pc5.sh`，保留现场 site.env。旧硬件入口的备份在 `~/lio_mid360_ws/backup/`。

PC5 的 Livox SDK 内置日志库与 RoboStack 的 spdlog 1.17 存在符号冲突。当前已在 PC5 用 `bash ~/h1_deployment/build_livox_isolated.sh` 从原机 SDK 静态库重链，保留 C 接口。重新部署时将 `realworld/deployment/build_livox_isolated.sh` 和 `pc5.sh` 一起同步到 `~/h1_deployment/` 并执行一次构建脚本。仅雷达子进程通过 ros2 run 的 --prefix 加载同目录 livox_sdk 下的独立库，无需全局设置 LD_PRELOAD。已做禁止创建网络套接字的 SDK 离线对照测试，仍需实测雷达启动和点云接收。

## 运行

先按日常流程对时。每个 PC5 建图、保存或定位终端加载以下环境，网卡与部署配置保持一致。

```bash
source ~/lio_mid360_ws/setup_lio.sh
cd ~/sim/newton_h1_2_scene
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth10"/></Interfaces></General></Domain></CycloneDDS>'
```

1. 首次启动硬件时，用下列命令替换日常 PC5 硬件命令。已有 custom 会话直接复用，不要重复启动。默认 pointcloud 模式不变。

```bash
ros2 launch realworld/deployment/pc5_drivers.launch.py lidar_format:=custom
```

2. 在单独的 PC5 终端启动建图。使用原有遥控流程覆盖需要定位的位置，尽量闭环。实时地图和轨迹分别在 `/lio_sam/mapping/map_global` 和 `/lio_sam/mapping/path`，固定坐标系为 odom。

```bash
ros2 launch realworld/deployment/pc5_slam.launch.py mode:=mapping
```

3. 停稳后保持建图进程运行，在另一终端保存地图。**上游保存服务会先递归删除目标目录**，只使用全新的专用目录。下面按时间生成目录，destination 由上游拼接在 HOME 后。返回 success 后记下实际目录，再退出建图进程。

```bash
MAP_DIR="/h1_maps/lab_$(date +%Y%m%d_%H%M%S)"
echo "$HOME$MAP_DIR"
ros2 service call /lio_sam/save_map lio_sam/srv/SaveMap "{resolution: 0.0, destination: '$MAP_DIR'}"
```

4. 在保存地图的终端运行下面的定位命令。下次开机时启动 custom 驱动后直接使用此命令，将 map_directory 换成记录的完整目录。建图与定位二选一，不要另开上游 run.launch.py。

```bash
ros2 launch realworld/deployment/pc5_slam.launch.py mode:=localization map_directory:="$HOME$MAP_DIR"
```

## 数据和限制

- 驱动发布 `/livox/lidar_custom` 和 `/livox/imu`。上游按 g 换算加速度，部署时需确认实测静止模长约为 1。launch 采用所有扫描线，复用去畸变后的 PointCloud2 供原查看器订阅 `/livox/lidar`，该话题随 LIO 启停，点云已过滤。
- 定位只读二进制 `GlobalMap.pcd` 和 `trajectory.pcd`。启动时在优化后的轨迹点构造分高度的极坐标占据描述子。按相同时间戳配对已在 odom 中的特征点云和里程计，累积 5 帧，每秒尝试一次匹配。首次全局搜索位置和朝向，之后优先用上次结果做 ICP，失配后重新搜索。假设两次 LIO 都以重力对齐，求解 XYZ 和偏航。地图未覆盖区域、重复结构及稀疏观测可能无法定位或出现误匹配。
- 匹配成功后，将新鲜的地图配准结果应用于上游 `/odometry/imu` 融合里程计，约 20 Hz 发布 `/h1/localization/odometry` 和 TF `map → odom → h1_lio_sensor`；配准、雷达输入或融合里程计过期时暂停输出。上游动态 TF 隔离在 `/lio_sam/tf`，两个虚拟帧 `h1_lio_base → h1_lio_raw` 的单位静态变换发布到 `/tf_static`，仅供上游融合节点使用，避免空父坐标系；它不声称真实外参。输出按本项目约定直接作为机器人导航位姿。定位模式仍运行上游的在线局部建图，不写回历史地图。
- PC5 已完成两个包的编译安装、四个可执行文件的动态链接检查和 4 项离线测试。尚未启动真机节点、回放真实雷达数据或验证现场定位精度。
- IMU 预积分进程的标准输出和错误会同时写入 ROS launch 日志目录与终端，以便记录异常退出前的报错；改动需在下次启动后生效。
- 高频定位输出及 TF 修复已通过离线测试及 TF 隔离合成测试；高频定位尚未用真实数据回放、三机联调或真机行走验证，不能据此认定定位精度或导航安全性。
- PC5 的 `imu_correction_gate.py` 只转发预积分节点使用的里程计修正：等待节点订阅和 IMU 时间覆盖修正区间后才开始，并拒绝重复时间或没有 IMU 样本的区间。原始雷达 IMU 不改时间戳，其他 LIO 节点仍使用原话题。IMU 时间戳倒退、异常或中断超过 0.25 秒时门控锁定并停止转发，需检查后重启定位流程。该门控在隔离 ROS 域用合成 IMU 和延迟里程计复现过原有异常，加入门控后节点保持运行并输出 IMU 里程计；尚未验证真实数据重放和真机定位精度。

## 仅验证雷达与地图

无需 PC3。机器人须有独立可靠的防倾倒和移动支撑，不能依靠未使能的双腿站立。PC5 没有运行其他 Livox 驱动时，可用 `bash ~/h1_deployment/pc5.sh lidar custom` 替代整套硬件 launch。建图、保存和定位沿用上文步骤。保存成功后退出 mapping，再启动 localization。

Laptop 的本地辅助脚本位于项目的 `outputs/lio_view.py`（未纳入 Git）。在项目根目录加载 `source realworld/env/activate_ros2.sh` 后，用 `python outputs/lio_view.py --offline ~/h1_maps/地图名` 查看从 PC5 复制的 GlobalMap.pcd 和 trajectory.pcd，无需 ROS 通信。绿线为建图关键帧轨迹，首尾距离只有在回到同一位置时才有参考意义，不能单独代表地图精度。

实时查看时另加载 `source realworld/deployment/site.env`、`export UNITREE_NETWORK_INTERFACE="$LAPTOP_INTERFACE" ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0` 和 `source realworld/env/setup_unitree.sh`。建图用 `python outputs/lio_view.py`，重定位用 `python outputs/lio_view.py --map ~/h1_maps/地图名/GlobalMap.pcd`。按终端打印的地址打开浏览器，一次只运行一个查看器。蓝线为当前轨迹，实时重定位轨迹仅保留在查看器内。

## 直线导航（未完成真机验证）

此功能从当前定位直线走向 Laptop 地图上指定的目标，接近目标后原地转到指定朝向；不做障碍检测、避障或路径规划。导航以 `/h1/localization/odometry` 的雷达位姿直接作为机器人位姿，现场须先在不行走时核对地图位置和朝向。确认整段路径空旷，准备现场支撑和原有遥控器停控手段。默认远处发出 0.3 m/s 前进指令，距离目标不超过 0.4 m 后改为 0.2 m/s 并保持微调速度，直至到点或取消；实际速度、转向、到点和停止距离尚未验证。

PC3 的 [navigation.yaml](navigation.yaml) 集中设置前进速度、微调距离和速度、最大转向速度、到点距离、初始/最终朝向容差、重新转向阈值、最终转向取消距离、稳定时间和定位超时。微调距离须大于到点容差，微调速度不能超过前进速度。距离单位为 m，角度为 rad，角速度为 rad/s；文件注释列出默认值。初始转向、到点和最终朝向分别要求连续新定位消息满足容差 `settle_time_s`（默认 0.5 秒）；期间发送零行走指令，超出容差重新计时，重复使用同一条定位消息不会推进计时。修改后按现场规程停控并重启 PC3 运控，日志中的 `Navigation config:` 会显示加载路径、各参数和实际受策略限制的转向上限。文件缺失、参数缺失/拼错、无效数值或超过安全上限时拒绝启动；前进速度上限仍为 0.5 m/s，转向上限仍为 0.3 rad/s 且不超过策略上限，定位超时最多 0.5 s。速度是指令，容差是定位判断；调整它们不能修复地图定位偏差，也不代表实测到位。

离线检查 YAML 和运控模型可在项目目录执行：`PYTHONPATH=src H1_DIRECT_NAVIGATION=1 .pixi/envs/default/bin/python realworld/grasp/real_grasp.py --stand-only --check`；此检查不初始化 ROS、不发送命令。

1. PC5 按上文启动 custom 驱动和已有地图的 localization。将同一地图的 `GlobalMap.pcd` 复制到 Laptop；地图必须与 PC5 定位所用地图一致。
2. PC3 按[日常流程](../deployment/DAILY_STARTUP_TMUX.md)启动：只导航使用 `export H1_CONTROL_MODE=stand H1_DIRECT_NAVIGATION=1`；导航到桌前后抓取使用 `export H1_CONTROL_MODE=grasp H1_DIRECT_NAVIGATION=1`，并按日常流程设置同一个已示教任务目录、相机和策略，启动 PC5 硬件及识别。示教模式不启用导航。启用站立策略并保持遥控摇杆居中；不要按 A 开启遥控行走。
3. Laptop 在项目目录运行：

   ```bash
   bash realworld/deployment/laptop.sh navigation --map /地图目录/GlobalMap.pcd
   ```

   在同一台 Laptop 的浏览器打开终端显示的 `http://127.0.0.1:9093`。只运行一个地图页面进程。页面允许在离线地图上选点并提交，不依赖 Laptop 收到定位或控制状态；PC3 仍检查位姿时间戳和接收新鲜度，可能拒绝导航。若收到位姿，页面显示最后的位姿和时间偏差。在目标位置按住鼠标并拖动，红色箭头指定到达时的朝向，松开后按“开始导航”。状态显示 `turn`、`walk` 或 `final_turn` 才表示 PC3 已接受，`idle` 表示未运行。页面不能检测障碍或保证目标可达。
4. 页面有焦点时按空格或点击“停止导航”，仅取消导航并置零行走指令，站立策略继续运行。失焦、关闭页面、定位过期、心跳中断、遥控操作和命令发布者不唯一时也会取消；重新开始需重新点击。页面 `result: reached` 仅代表定位条件满足；`cancelled`、`pose_lost` 或 `position_drift` 不代表到位。抓取模式需现场确认机器人真实停稳和桌前位置后，人工按遥控器 `X` 启动原共同抓取状态机，不自动抓取；导航中按 `X` 或 `B` 只取消导航，须停稳后再按 `X`。遥控器 `L1+Up+A` 或 `L2+Up+Left` 仍是原有停控方式。页面失焦时不能依赖空格。

部署需同步 PC3 的 `realworld/grasp/real_grasp.py`、`operator_control.py`、`realworld/localization/direct_navigation.py` 和 `realworld/localization/navigation.yaml`；日后修改导航参数须修改 PC3 上的 YAML，或从 Laptop 同步后重启 PC3 运控。Laptop 同步 `realworld/localization/` 与 `realworld/deployment/laptop.sh`，并使用已有 ROS 环境和现场网卡配置；PC5 继续使用已有定位部署。目标朝向使用 `start_heading` 指令，旧版 PC3 不会执行此指令，避免忽略朝向；旧版页面的 `start` 指令也不会被新版 PC3 执行。以上为代码路径和离线测试，未进行三机联调或真机验证。

PC3 的 `h1_control` 环境还需 ROS Humble `nav_msgs`。当前 PC3 已离线安装 `ros-humble-nav-msgs 4.9.1 np2py312h61f2ce4_15`，并在加载 bridge 环境后验证 Odometry 类型支持；其他 PC3 环境需自行核对对应依赖版本。

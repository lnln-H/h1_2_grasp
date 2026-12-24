# 只读查看器

默认显示机器人模型、身体姿态和可信的 FoundationPose 估计；相机和雷达按需订阅。不发送动作或启停服务，运行与抓取程序独立，不需要重新编译 bridge。

## 离线查看头部相机位姿

在有图形桌面的电脑上，从项目目录运行：

```bash
pixi run python realworld/visualization/tools/show_head_camera_mujoco.py
```

MuJoCo 窗口可用鼠标旋转和缩放；橙球标记名义光学原点，绿箭头是光学 Z（向前），红箭头是光学 X（图像向右），蓝箭头是光学 Y（图像向下）。该脚本只展示模型默认关节姿态与名义外参，不连接真机、不运行物理仿真；模型没有头部相机外壳，且未包含彩色传感器内部偏移或安装误差，不能据此验证实机标定。

## 真机：一个终端

当前 PC3 / PC5 部署在笔记本运行查看器，按已有 `realworld/deployment/site.env` 选择实际网卡：

```bash
cd /home/lnln/sim/newton_h1_2_scene
bash realworld/deployment/laptop.sh viewer
```

完整启动顺序见[日常启停](../deployment/DAILY_STARTUP_TMUX.md)。下列展开命令供需要手动加载环境时使用；其中网卡名须替换为实际接口。

`--observe-client` 可额外订阅目标曲线；`--serve` 提供浏览器页面；`--language zh/en` 选择语言。

```bash
cd /home/lnln/sim/newton_h1_2_scene
source realworld/env/activate_ros2.sh
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export UNITREE_NETWORK_INTERFACE=enp8s0
source realworld/env/setup_unitree.sh
source /home/lnln/pose_tracker_ros2/install/local_setup.bash
cd /home/lnln/sim/newton_h1_2_scene/realworld/visualization
python -m h1_2_viewer.cli --config h1_2_viewer/config/h1_2_live.yaml \
  --serve --language zh
```

打开终端打印的完整地址；Ctrl+C 关闭查看器，不影响控制程序。默认网页端口 9090，图像选择页 9091；端口冲突可改 `--web-port`、`--grpc-port`、`--image-port`。
新连接按记录顺序加载模型、静态坐标系和实时数据；初次加载可能需要等待，加载完成后才可正确显示三维场景。
打开图像选择页 `http://127.0.0.1:9091/`，勾选头部深度或雷达点云后才订阅对应数据；取消勾选、关闭页面或会话超时后取消订阅并清除点云。多页面选择取并集。头部彩色深度点云需要同时订阅头部 RGB、深度和相机内参，使用同时间戳、同坐标系和分辨率的配对，不满足条件时等待而不显示未经配准的点云。单独选择彩色图只订阅彩色图。

勾选“头部深度／左手深度／右手深度”时，对应的三维深度点云也会显示；取消勾选、关闭图像页或会话超时后清除相应点云层。左右手默认使用 `aligned_depth_to_color` 深度及其 `camera_info`，自动订阅同一相机彩色图并按相同时间戳配对，显示彩色点云。图像页需保持打开，可另开标签页查看三维场景。
右手点云使用抓取程序相同的手眼标定转换到 `right_base_link`；左手需要有效的相机安装 TF 才能叠加到机器人场景，未配置时不会套用右手参数。缺少内参、配对或坐标变换时，先检查相机话题及“调试 → 连接状态”的错误信息。点云沿用头部点云的 5 Hz、采样步长和最大深度配置。

关节显示在每次收到并渲染最新反馈时重发完整的已测量身体、手指及 mimic 关节变换，静止和微小角度变化也会更新；不再依赖旧历史中的关节变换。DDS 接收线程独立运行，显示默认 10 Hz，每次取最新样本，不按队列回放积压数据。反馈停止时，连接状态仍会报告超时，保留的最后姿态不代表新测量。

实时服务端历史缓存默认限制为 64 MiB（低于 100 MB）；Rerun 保留静态模型数据，服务端缓存限制不等同于 Python 进程或浏览器总内存上限。雷达默认 5 Hz、最多 4000 显示点；头部深度默认 5 Hz、每 8 像素采样。默认配置不订阅手部或控制目标；需要时可用自定义配置及 `--observe-client` 显式启用。

FoundationPose 直接订阅 `/pose_tracker/object_poses`，按消息中的物体 ID 显示坐标轴和 mesh；不需要在 Laptop 手动配置物体 ID。查看器读取 Laptop 上 `realworld/deployment/config/pc5_tracker.yaml` 的副本及其相对于项目根目录的 mesh 文件，按清单的 `mesh_scale` 加载；必须同步为 PC5 当前使用的清单和完全相同的模型，ROS 位姿消息不包含 mesh，查看器无法自动验证两机文件一致。缺失或路径不在项目内的模型只显示坐标轴，并在“调试 → FoundationPose”提示。网格最多 5 Hz 更新；跟踪不可信、时间匹配失败或数据过期时清除。可视化环境需安装 `trimesh`。

抓取程序接受 observe 位姿时，三维场景额外显示 `observe_block`：这是任务实际采用的物体位姿，与实时跟踪的 `foundation_<物体ID>` 分开。调试页的“Observe 物体位姿”显示其骨盆系位置和四元数。IK 失败后仍保留，新任务或任务重置时清除。

FoundationPose 实时显示按消息坐标系选择右腕或头部转换，并在状态中标出相机坐标系。头部使用模型 `camera_link` 名义安装位姿及序列号 `337122072003` 的彩色相机内部出厂 TF，假设模型 `camera_link` 与设备 `head_link` 重合；若 PC3 使用自定义头部外参覆盖，实时显示不会读取该覆盖，应以控制端接受的 `observe_block` 为准。显示来自哪个相机由 PC5 tracker 的输入决定，切换须按日常流程重启对应进程。
数据来自 `/h1_2/grasp/observe_object_pose`（`geometry_msgs/PoseArray`，骨盆系，空数组表示清除），与点云、图像页勾选无关；晚启动查看器也能收到抓取程序保留的最近一次结果。更新后需重启查看器和抓取程序。

## 无机器人演示 / 首次安装

首次独立安装需 Python≥3.11；Rerun 版本由包固定。已有本机环境直接运行上面的命令。

```bash
cd /home/lnln/sim/newton_h1_2_scene/realworld/visualization
python -m pip install -e .
h1-2-models fetch
h1-2-viewer --demo --serve --language zh
```



## 结束运行

在查看器终端按 Ctrl+C；身体控制程序和设备驱动保持原状。

[相机与雷达启动](../deployment/DAILY_STARTUP_TMUX.md) · [MID360 建图与定位](../localization/README.md) · [真机启动](../README.md)

# 只读查看器

显示身体、灵巧手、相机、雷达、FoundationPose 和控制目标；不发送动作或启停服务。运行与抓取程序独立，不需要重新编译 bridge。

## 真机：一个终端

当前 PC3 / PC5 部署在笔记本运行查看器，按已有 `realworld/deployment/site.env` 选择实际网卡：

```bash
cd /home/lnln/sim/newton_h1_2_scene
bash realworld/deployment/laptop.sh viewer
```

完整启动顺序见[日常启停](../deployment/DAILY_STARTUP_TMUX.md)。下列展开命令供需要手动加载环境时使用；其中网卡名须替换为实际接口。

`--observe-client` 显示目标曲线；`--serve` 提供浏览器页面；`--language zh/en` 选择语言。

```bash
cd /home/lnln/sim/newton_h1_2_scene
source realworld/env/activate_ros2.sh
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export UNITREE_NETWORK_INTERFACE=enp8s0
source realworld/env/setup_unitree.sh
source /home/lnln/pose_tracker_ros2/install/local_setup.bash
cd /home/lnln/sim/newton_h1_2_scene/realworld/visualization
python -m h1_2_viewer.cli --config h1_2_viewer/config/h1_2_live.yaml \
  --observe-client --serve --language zh
```

打开终端打印的完整地址；Ctrl+C 关闭查看器，不影响控制程序。默认网页端口 9090，图像选择页 9091；端口冲突可改 `--web-port`、`--grpc-port`、`--image-port`。
图像页勾选需要显示的相机图像。

勾选“头部深度／左手深度／右手深度”时，对应的三维深度点云也会显示；取消勾选、关闭图像页或会话超时后清除相应点云层。左右手默认使用 `aligned_depth_to_color` 深度及其 `camera_info`，自动订阅同一相机彩色图并按相同时间戳配对，显示彩色点云。图像页需保持打开，可另开标签页查看三维场景。
右手点云使用抓取程序相同的手眼标定转换到 `right_base_link`；左手需要有效的相机安装 TF 才能叠加到机器人场景，未配置时不会套用右手参数。缺少内参、配对或坐标变换时，先检查相机话题及“调试 → 连接状态”的错误信息。点云沿用头部点云的 5 Hz、采样步长和最大深度配置。

关节显示在每次收到并渲染最新反馈时重发完整的已测量身体、手指及 mimic 关节变换，静止和微小角度变化也会更新；不再依赖旧历史中的关节变换。DDS 接收线程独立运行，显示默认 10 Hz，每次取最新样本，不按队列回放积压数据。反馈停止时，连接状态仍会报告超时，保留的最后姿态不代表新测量。

抓取程序接受 observe 位姿后，三维场景额外显示 `observe_block`：这是任务实际采用的物体位姿，包含规划时的纸盒对称姿态修正，与实时跟踪的 `foundation_block` 分开。调试页的“Observe 物体位姿”显示其骨盆系位置和四元数。IK 失败后仍保留，新任务或任务重置时清除。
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

[头部相机启动](docs/HEAD_CAMERA.md) · [MID360 显示启动](docs/MID360_LIVE.md) · [真机启动](../README.md)

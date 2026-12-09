> 历史交付说明：2026-11-27 的离线包与控制电脑运行方案。下文“明天”和“新机”均指当时任务，不代表当前部署或新的执行授权。当前入口见[部署导航](../README.md)，历史包保留用于恢复。

# 新 H1-2 部署（2026-11-27，同一台控制电脑）

明天由 Codex 接入新机器人后直接执行，先读[现场部署接手文档](../DEPLOYMENT_HANDOFF_20261127.md)。其中记录了已有授权、依赖基线、现场调查顺序和验收标准。

交付目录 `/home/lnln/sim/deployment_packages/h1_2_20261127/`，最终压缩包在其同级目录。先阅读本说明，不要把笔记本 x86 的环境装进 ARM PC5。

## 包含内容

- `payload/pc5-aarch64-ubuntu20.04.tar.gz`：从原 PC5 只读备份的 Miniforge 本体和完整 `ros2_humble` 环境，含 Python、ROS Humble、CycloneDDS、RealSense SDK/ROS 驱动；新 PC5 不需要预装 Conda，不需要下载依赖。排除了 Conda 下载缓存。
- 同一离线包包含 Inspire H1 已编译程序、原有驱动源码、匹配的 `sensor_native` SDK、libspdlog、Unitree ROS 消息、MID360/Livox 驱动及其依赖、版本锁文件和原始 USB 规则。未复制 bridge 的 C++ 源码。
- `payload/laptop-bridge-runtime.tar.gz`：这台电脑外部 bridge 的安装备份（解引用安装软链接）和原参数，保留原路径结构；仅供本机恢复，不装到 PC5。
- `payload/project-snapshot.tar.gz`：任务源码、共用抓取状态机、模型资产、真机配置、标定/查看器/脚本、Tracker 源码与已编译接口的快照。没有复制新的抓取状态机。旧手眼标定、示教与调参是备份，不是新机器人已验证配置。
- `scripts/`：现场配置模板、PC5 离线安装和驱动启动脚本、笔记本启动脚本；`SHA256SUMS` 用于逐文件校验。

本包按原 PC5 **aarch64、Ubuntu 20.04、用户 unitree、固定前缀 `/home/unitree/miniforge3`** 制作。其他架构、系统或用户名需另做适配，安装器会拒绝不匹配项。不是整机系统镜像，不包含 JetPack、内核、固件或系统基础库。安装后仍须在新机完成依赖和硬件验收。

同一台控制电脑沿用当前 Pixi、Newton、FoundationPose 环境及 `/home/lnln/pose-tracker-weights`，不用重装。包不包含这些大环境和识别权重，不能拿来给另一台控制电脑全新安装。

## 1. 现场配置与上传

在本机解压外层压缩包（或直接使用已经展开的交付目录），进入 `h1_2_20261127`：

```bash
sha256sum -c SHA256SUMS
cp scripts/site.env.example scripts/site.env
nano scripts/site.env
```

填写新 PC5 的 SSH 地址、两端网卡、灵巧手串口。相机序列号可安装后枚举，再填写。使用 `ip -br addr` 确认网卡；这台电脑最近使用的 USB 网卡为 `enxec1ac310d01d`，文档中的 `enp8s0` 为另一接口，按实际接线选择。

```bash
scp -r /home/lnln/sim/deployment_packages/h1_2_20261127 unitree@192.168.123.165:/home/unitree/
ssh unitree@192.168.123.165
```

新机同 IP 的 SSH 指纹应现场核对，不要关闭 SSH 主机身份检查。新 PC5 若已有同名安装目录，安装器会停止，不覆盖。

## 2. PC5 完全离线安装（无需 Conda）

在新 PC5，使用 unitree 用户执行。使用未加载系统 Foxy/Noetic 的终端；若登录时有 ROS 菜单，按 Enter 跳过，脚本会自行加载 Humble：

```bash
cd /home/unitree/h1_2_20261127
bash scripts/install_pc5.sh
cp scripts/site.env /home/unitree/h1_deployment/site.env
bash /home/unitree/h1_deployment/pc5.sh check
bash /home/unitree/h1_deployment/pc5.sh enumerate
```

上传占用约为压缩包大小，另预留至少 6.5 GB 解压空间。不运行 `conda install` / `pixi install` / apt；完整环境按原固定路径恢复。无需在 `.bashrc` 中初始化 Conda，启动器会加载它。

首次检查确认 Python 导入通过，所有 `ldd` 输出无 `not found`。相机可先枚举；如权限不足，使用包内原 PC5 规则（先核对内容），不要修改固件或内核：

```bash
cat /home/unitree/h1_2_20261127/scripts/60-ros-noetic-realsense2-camera.rules
sudo install -m 644 /home/unitree/h1_2_20261127/scripts/60-ros-noetic-realsense2-camera.rules /etc/udev/rules.d/60-h1-realsense.rules
sudo udevadm control --reload-rules
sudo usermod -aG dialout unitree
```

重新登录使串口组生效，拔插相机使 USB 规则生效。规则文件名沿用原 PC5，USB 权限规则不依赖 Noetic。用 `ls -l /dev/serial/by-id/ /dev/ttyUSB*` 核对真正的灵巧手串口，优先在 `site.env` 填稳定的 `/dev/serial/by-id/...`。

把枚举到的右/头/左相机序列号填入 **PC5** `/home/unitree/h1_deployment/site.env`；部署启动器不会使用旧机器人序列号。右手话题仍为 `/camera/right/...`。

## 3. PC5 驱动（每项独立终端）

```bash
bash /home/unitree/h1_deployment/pc5.sh cameras --right
bash /home/unitree/h1_deployment/pc5.sh hands
# 可选，先核对雷达配置中的主机/雷达 IP 与实际网络：
bash /home/unitree/h1_deployment/pc5.sh lidar
```

三相机：`cameras --right --head --left`。用 Ctrl+C 关闭对应驱动，不重复启动。Inspire 原驱动固定 DDS domain 0，右手 ID=1、左手 ID=2；新机手型和串口拓扑应一致。手驱动会接收 `/inspire/cmd` 并执行，启动前确认没有遗留手部命令发布者。

雷达配置在 `/home/unitree/livox_ws/src/livox_ros_driver2/config/MID360_config.json`，备份值为主机 `192.168.124.165`、雷达 `192.168.124.20`，不自动修改网卡 IP。抓取本身不依赖雷达。

## 4. 这台电脑启动

在交付目录内操作，命令使用本机原项目，无需恢复源码快照。各项开独立终端：

```bash
bash scripts/laptop.sh check
# 仅在相机、抓取停止时对时，随后重启相机：
bash scripts/laptop.sh sync
bash scripts/laptop.sh bridge
bash scripts/laptop.sh tracker
bash scripts/laptop.sh viewer
```

完成新机手眼标定与支撑确认后，才启动：

```bash
bash scripts/laptop.sh grasp --execute --ik-method cartesian_interpolate
```

正式真机入口仍为 `realworld/grasp/run.sh`；部署脚本只设置现场环境并调用原入口。`H1_BRIDGE_WORKSPACE` 指向外部已构建工作空间。启动顺序及遥控器详见包内 `docs/realworld.md`，标定步骤见 `docs/hand_eye.md`。

## 5. 新机验收

1. 两端 domain 0 / CycloneDDS，网卡和 IP 匹配；本机能收到 `/lowstate`、`/lf/lowstate`、`/inspire/state` 和右腕 RGB/对齐深度/内参。
2. 确认 `/lowcmd` 只有预期 bridge 发布，身体控制器只有一个；手部命令发布者也只有一个。
3. 核对相机时间戳、连续 RGB-D、关节反馈及左右手映射。环境检查通过不代表跨机话题已经通过。
4. **新机器人必须重新核对/采集手眼标定**。`realworld/grasp/config.yaml` 的 `hand_eye`、观察相机位姿及旧示教是上一台机器的数据；重装相机/支架后重新标定。按新机实际负载核对姿态、限位、支撑与调参，再人工使能。
5. 当前任务配置保留了原有 `motion_feedback_checks_enabled=false`、`interface_checks_enabled=false`、`runtime_error_policy=hold_last` 等设置，本次打包未改变它们；现场必须人工确认通信、所有权和实际到位状态。

仅打包及静态/环境检查已在原设备完成；不宣称已在新机器人验收，不自动站立、抓取、改网络或启用开机服务。退出前先处理支撑和手中物体，再按真机手册停机。

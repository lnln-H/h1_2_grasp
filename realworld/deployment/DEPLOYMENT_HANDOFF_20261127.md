> 历史记录（2026-11-27）：保留当时的部署背景和结果，不作为当前启动说明，也不代表新的执行授权。当前 PC3 / PC5 流程见[日常启停](DAILY_STARTUP_TMUX.md)。

# 新 H1-2 现场部署接手文档

日期：2026-11-27。准备于 2026-11-26。执行者：接入新机器人后的 Codex；控制电脑沿用 `/home/lnln/sim` 所在的这台电脑。

## 用户意图与已有授权

用户要求：准备驱动和脚本，连接新机器人后由 Codex 按实际硬件、依赖与配置完成安装，不让用户自行逐项照抄命令。用户已说明新 PC5 没有 Conda，也没有相机和灵巧手驱动。

连接后应继续执行环境调查、文件上传、依赖安装、现场配置、故障修复和验收，不再次询问是否开始这项部署。工具要求的系统权限仍按工具流程申请；需要 SSH/sudo 凭据或现场物理操作时，只请求缺少的那一项。不能把用户尚未回答当作已有凭据。

本次目标是完整安装并打通依赖和通信。实际站立、手部动作、示教和抓取需在现场支撑、控制权和人工准备就绪后执行，不因“安装完成”自动使能机器人。不能把旧机器人的标定当成新机器人的标定。

**注意：2026-11-26 已连接的 `192.168.123.165` 是原 PC5。明天开始任何写入前，先确认当前接线和 SSH 目标属于新机器人。不得现在向原机器人安装本包。**

## 固定入口与项目边界

先读 `/home/lnln/sim/AGENTS.md`，遵守以下边界：

- 原 bridge：`/home/lnln/sim/sairol_ws/src/humanoid_bridge`，Git 基线 `fdf89e9`；不得改项目代码或新增项目文件。
- bridge 作为外部已构建依赖使用；切换安装用 `H1_BRIDGE_WORKSPACE`，不复制 C++ 实现、补丁或构建器到任务项目。
- 真机硬件、驱动配置、相机和标定归 `newton_h1_2_scene/realworld/`。
- 共用抓取状态机归 `newton_h1_2_scene/src/h1_2_wbc/tasks/grasp/`；不得为新机器人再复制一套阶段。
- 正式真机入口：`/home/lnln/sim/newton_h1_2_scene/realworld/grasp/run.sh`。
- 不删除运行必需的状态、数值、限位或命令所有权检查。

## 已准备好的本机材料

| 材料 | 绝对路径 |
| --- | --- |
| 部署包（1,295,985,977 字节） | `/home/lnln/sim/deployment_packages/h1_2_20261127.tar.gz` |
| 外层 SHA256 | `/home/lnln/sim/deployment_packages/h1_2_20261127.tar.gz.sha256` |
| 已展开目录 | `/home/lnln/sim/deployment_packages/h1_2_20261127/` |
| 逐文件校验 | 上述目录的 `SHA256SUMS` |
| 详细安装命令 | 上述目录的 `README.md` |
| 安装器 | 上述目录的 `scripts/install_pc5.sh` |
| PC5 驱动入口 | 上述目录的 `scripts/pc5.sh` |
| 电脑端启动入口 | 上述目录的 `scripts/laptop.sh` |
| 待填写的现场配置 | 上述目录的 `scripts/site.env` |
| 可维护的脚本源文件 | `/home/lnln/sim/newton_h1_2_scene/realworld/deployment/` |

现有外层包 SHA256：`7d47c77c6815dbd065d370859ac920932cab732878d21904cbd7dc99836ab423`。这对应初始已验证压缩包；后续补充的本接手文档独立放在已展开目录，未改写该大压缩包。不要拿展开目录新增的文档来推断原压缩包损坏。

PC5 payload 内已包含 **Miniforge 本体、完整 Conda 环境及驱动**，不需要新机预先安装 Conda，不需要为了安装本包执行 apt/conda 在线下载。备份包含 RealSense SDK/ROS 驱动、Inspire H1 程序与 SDK、libspdlog、Unitree ROS 消息、MID360/Livox 驱动及锁文件。

电脑端沿用现有 Pixi/Newton/FoundationPose 环境和 `/home/lnln/pose-tracker-weights`，不要重新安装或用源码快照覆盖当前工作区。压缩包不包含电脑端这些完整环境和识别权重，不能用它给另一台电脑做全新安装。

## 已验证的事实与待调查项

原 PC5 是 `aarch64 / Ubuntu 20.04.5 / unitree`，Miniforge 安装前缀为 `/home/unitree/miniforge3`；这是备份环境的兼容基线，**不是新机已知事实**。

| 项目 | 已知基线 | 新机器人现场动作 |
| --- | --- | --- |
| PC5 地址 | 原机 `192.168.123.165` | 核实实际地址、主机身份及 SSH 登录 |
| PC5 架构/系统 | 原机 ARM64 / Ubuntu 20.04 | 读取 `uname -m`、`/etc/os-release`、glibc/JetPack 信息 |
| 用户与 HOME | 原机 `unitree`、`/home/unitree` | 核对实际用户和目录 |
| 控制电脑网卡 | 最近使用 `enxec1ac310d01d`，另有 `enp8s0` | 按实际接线与路由选择 |
| PC5 网卡 | 原机 `eth10` | 读取实际网卡、地址和路由 |
| DDS | 真机 domain 0、CycloneDDS、跨机 | 配置两端一致，仿真 domain 25 不混用 |
| 灵巧手 | Inspire H1，右 ID=1、左 ID=2，原串口 ttyUSB0 | 核对手型、串口/稳定 by-id 路径、权限 |
| 相机 | 头/左右腕按序列号绑定 | 枚举新机，实际确认哪台位于右腕后填写 |
| 雷达（可选） | 原主机 192.168.124.165，MID360 192.168.124.20 | 核对真实拓扑再改 JSON/网络 |
| 手眼/观察位/示教 | 均为原机器人数据 | 新机重新核对和标定，不直接沿用验收结论 |

已通过的检查：内外压缩完整性、逐文件校验、关键运行文件与硬链接、脚本语法、相机序列号配置逻辑、本机控制环境导入和包定位、站立策略 339→12 维离线推理及共用抓取模块检查。原 bridge 仍为干净的 `fdf89e9`。**未在新 PC5 安装、未验证新机跨机通信、未执行新机器人动作。**

## 明天接入后，Codex 按此顺序执行

### 1. 确认对象与读取现场环境

先确认用户已经接上新机器人。读取电脑端 `ip -br addr`、`ip route`，找到实际直连网卡；使用用户提供或现场确认的 PC5 地址。SSH 指纹变化应按新机身份核对处理，不关闭主机身份校验。

通过 SSH 读取系统版本、架构、用户/HOME、磁盘、现有安装目录、驱动进程、相机 USB、串口、网卡及相关系统服务。先确认新机器人是否有原厂正在运行的驱动或控制器，避免重复启动。

记录这次现场读到的值；文档中的旧 IP、网卡和相机编号都只是线索。不要用旧机器人地址可达代替新机器人身份确认。

### 2. 根据实际兼容性选择安装路径

若新 PC5 是 ARM64 / Ubuntu 20.04 / unitree 且固定前缀可用，直接使用现有离线安装器。先校验本机包、填写现场配置并上传展开目录，然后在新 PC5 执行：

```bash
cd /home/unitree/h1_2_20261127
bash scripts/install_pc5.sh
cp scripts/site.env /home/unitree/h1_deployment/site.env
bash /home/unitree/h1_deployment/pc5.sh check
```

安装器要求至少 6.5 GB 可用解压空间（不含上传包），检查已有目录并拒绝覆盖，不启动任何驱动，不添加开机服务。

若系统、架构、用户名或已有目录不匹配，不能通过删掉安装器检查来硬装。由 Codex 继续核对 ABI、可用环境与安装位置，准备相容依赖或迁移方案并完成能完成的部分；固定前缀环境不支持随意换目录。现有离线包不保证支持不同架构/系统。若需要额外下载、缺少匹配的离线材料或必须替换已有服务，应具体报告所缺条件及受影响范围，不让用户从头自行研究。

已有目录先判断是否兼容、是否正在使用；必要时保留原文件和恢复路径。禁止为了重跑脚本直接删除旧安装。

### 3. 配置 USB、串口、相机与 DDS

由 Codex 按 `README.md` 安装需要的 USB 权限规则、配置串口组；sudo 密码由用户在工具/终端交互中输入，不写入配置文件或日志。组变更后重新登录，必要时请用户拔插相机。

执行 `pc5.sh enumerate`，填写 PC5 `/home/unitree/h1_deployment/site.env` 中的相机序列号。安装器/启动器不依赖 `pyrealsense2`：原 PC5 使用 C++ SDK 与 ROS 相机节点，没有安装此 Python 绑定。

更新本机交付目录 `scripts/site.env` 与 PC5 现场配置，两端配置需要一致。设置 domain 0 / CycloneDDS / 实际网卡，核对灵巧手的实际串口。相机、抓取停止时才能对时，对时后重启相机。

MID360 若现场需要使用，由 Codex 修改新机自己的配置：`/home/unitree/livox_ws/src/livox_ros_driver2/config/MID360_config.json`，按实际雷达和主机 IP 配置，不照搬原机数值。抓取不依赖雷达，不让可选雷达阻塞基本抓取依赖安装。

### 4. 分层验收与启动

先完成静态导入、`ldd` 和设备枚举，确认无缺库；随后按实际控制权和现场准备情况启动所需驱动，在电脑端验证跨机数据。每个长期进程记录启动命令、日志位置、PID/终端及停止方式。

电脑端使用 `scripts/laptop.sh check` 和 `scripts/laptop.sh grasp --check` 做离线检查。不要因为这些通过就宣称硬件验收通过。

需要接入真机的服务按项目手册顺序运行：bridge → PC5 相机/已有或新装的手驱动 → FoundationPose → 抓取入口 → 人工遥控器使能。确认低层命令所有权；bridge 本体不改动。

核对 `/lowstate`、`/lf/lowstate`、`/inspire/state`，以及 `/camera/right/color/image_raw`、`/camera/right/aligned_depth_to_color/image_raw`、`/camera/right/color/camera_info` 的实际消息、频率、时间戳和数据内容。可用 `ros2 topic info -v`、带超时的一次消息接收验证，不能仅用 topic list 判断成功。

确认 `/lowcmd` 只有预期 bridge 发布、身体控制器只有一个；手部命令来源也需确认。注意当前抓取微调关闭了部分接口/实测到位阻断检查，必须实际核对通信和控制权；此次部署不擅自更改任务策略。

### 5. 标定与交付

新机手眼标定按 `/home/lnln/sim/newton_h1_2_scene/docs/hand_eye.md` 执行，实际写入 `realworld/grasp/config.yaml` 的新机 hand_eye，核对观察位和负载。采样需要用户配合固定标定板、托护和操作机器人时，明确说明所需动作。

最终真机入口仍是 `realworld/grasp/run.sh`。真实动作只在现场准备完成后人工使能；安装阶段不自动触发站立、开合手或抓取。

结束时把实际安装版本、主机/网卡、串口与相机映射、最终配置位置、验收结果、仍未验证项及恢复办法写到本目录的 `NEW_ROBOT_ACCEPTANCE_20261127.md`，并向用户给出明确完成状态。未执行的硬件/标定/动作检查写“待验证”，不能写“通过”。

## 新机完成标准

- Conda 本体和所需 ROS/SDK/驱动安装可用，断网后可启动，无缺库。
- USB/串口权限可用；实际设备映射已记录；现场配置已保存。
- 电脑端现有环境可用，跨机 DDS 数据实收通过，时间戳正常。
- 必需驱动无重复实例，命令所有权清楚；只保留用户需要的运行进程。
- 新机标定已完成或清楚标注仍需采样；不把原机标定算作已完成。
- 留下可复用启动方式、停止方式和安装/验收记录，用户不需要重新拼装步骤。

## 明天用户可直接说

“已经接上新 H1-2，请读取 `/home/lnln/sim/newton_h1_2_scene/realworld/deployment/DEPLOYMENT_HANDOFF_20261127.md`，按文档先完成这台新机器人的依赖安装和配置。”

新聊天也可用这条路径接手；不能只依赖今天聊天的记忆。

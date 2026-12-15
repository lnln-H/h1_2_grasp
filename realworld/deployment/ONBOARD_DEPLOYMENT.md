# PC3 运控 / PC5 传感器与识别迁移记录

> 历史安装与验收记录，内容反映记录时点，旧 launch、设备分工和下一步不作为当前操作说明；请以[日常启停](DAILY_STARTUP_TMUX.md)和[系统架构](ARCHITECTURE.md)为准。

## 最新状态：PC5 仅保留 pose_tracker（2026-12-09）

按用户明确要求已删除 PC5 ros2_humble；Conda 当前只保留 base 和 pose_tracker。此前双环境及保留旧环境回退的说明均为历史。pc5_humble_py312 未创建。base 是 Conda 管理环境，不作为业务运行环境。

在 pose_tracker 完成并通过：Python 3.12、Torch 2.5.1 / CUDA 12.2、torchvision 0.20.1、Warp 1.18、nvdiffrast 0.4、pose-tracker-core 安装；原 GPU 验收脚本的矩阵运算、cuDNN 卷积、Warp 显存回读、nvdiffrast 实际栅格化全部通过；FoundationPose 原 refiner/scorer 权重加载和合成输入推理、SAM2 原权重加载和合成图像编码通过。记录为 PC5 /home/unitree/h1_onboard_staging/single-env-model-tests.log。未据此宣称真实相机位姿效果已验收。

驱动同版本重建在 /home/unitree/h1_onboard_staging/h1_pc5_rebuild_sensors_py312.sh，日志 sensors-py312-build.log；使用原 librealsense 2.58.3、realsense-ros 4.58.4、cv_bridge 3.2.1 及原 RoboStack OpenCV 5 补丁、现有 Livox/Unitree 消息源码。最后成功读到 SDK 约 156/358；此后 SSH 连续返回 Connection closed，构建结果未确认。项目已有 test_pose_network_gpu.py 已发起，结果尚未取回，不能记为通过。

用户已批准 pc5.sh / start_three_realsense.sh 激活 pose_tracker 并加载 /home/unitree/sensor_py312_ws/install 的环境路径适配；本机文件已更新，尚未同步 PC5。当前 PC5 旧脚本仍可能引用已删除环境，暂不能运行总 launch。需 PC5 恢复连接后完成构建、同步两份入口，再验证单台已接入 D435i。最后检查仅枚举到一台相机、无手部串口，三相机及手部实流尚不能验收。未启动 PC3 运控、未发送手部动作。

日常操作见 [PC3 / PC5 tmux 启停流程](DAILY_STARTUP_TMUX.md)。以下内容包含历史安装过程；用户最新反馈编译已完成，本次仅整理操作流程，未重新执行安装或实流验收。

更新日期：2026-12-08。本文记录实际状态，不代表已完成两机运行验收。

## 已确认的部署分工

- PC3：外部原 bridge、站立/遥控/真机抓取控制，继续使用共同抓取状态机与 `realworld/grasp/run.sh`。
- PC5：三台相机默认全部启用、原 Inspire、原 Livox、FoundationPose/SAM2。
- 控制电脑：最终只运行只读查看器。迁移完成前不要把“已打包”当成已经完成切换。

## 现场结果

PC4 `unitree@192.168.123.164` 当前多次返回 No route to host，电脑邻居状态 FAILED。用户已确认 PC4 确实连不上，并要求运控改放 PC3、先安装 Conda 环境；不再等待 PC4。PC3 已确认 unitree@192.168.123.163，免密 SSH 已安装并验证。未写入 PC4，不能判断其当前系统/安装状态，不能宣称 PC4 部署完成。

PC3 hostname 为 unitree-h1-2-nx3，aarch64 / Ubuntu 20.04.5 / L4T R35.3.1，eth10=192.168.123.163。已在 /home/unitree/miniforge3 安装官方 ARM Miniforge，创建 h1_control（Python 3.12 / Humble）；rclpy、ONNX Runtime 1.31.0、MuJoCo 3.15.0 导入通过，时钟通过原 connect_pc5.sh 的 H1_PC5_SSH 覆盖同步。原 bridge fdf89e9 已在独立外部工作区 /home/unitree/humanoid_bridge_ws 原生构建通过，使用原 BUILD_BOOSTER_T1=OFF / BUILD_AGIBOT_X2=OFF，未修改 C++ 或 CMake 源码。原 pose_tracker_msgs 已构建；RobotClient/AddObject 导入通过，H1_2_bridge 为 ARM64 且 ldd 无缺失。原真机参数原样同步（保留本机已有两处踝关节 dq_limit=25.0），/home/unitree/sim/sairol_ws 链接到此外部工作区以保持原配置路径。没有把 C++ 实现放入任务项目。

PC5 `unitree@192.168.123.165` 为 `unitree-h1-2-nx5`，Orin NX、aarch64、约 16 GB 内存，Ubuntu 20.04.5 / Jetson Linux R35.3.1 / CUDA 11.4.19 / TensorRT 8.5.2。

PC5 免密 SSH 已配置并验证；原脚本已完成对时。原离线包已恢复 `/home/unitree/miniforge3` 和 `ros2_humble`（Python 3.14.10）、`sensor_native`、`dfx_inspire_service`、`unitree_msgs_ws`、`livox_ws`、`h1_driver_syslibs`、`h1_deployment`。原 `pc5.sh check` 通过，无驱动启动或控制命令发送。

用户已在终端完成原 USB 规则、dialout 组及原 DDS 16 MB 缓冲配置。新 SSH 会话已验证 dialout 和缓冲值。

PC5 目前 USB 只枚举到根集线器，未接入三台相机或 Inspire 串口；用户要求先装软件、稍后接设备。实际三相机序列号、左右手接线及雷达子网待现场读取，未把旧机数据当作新机已验收配置。原 Livox 配置使用主机 192.168.124.165，当前 PC5 仅有 eth10 的 192.168.123.165 地址；尚未改变网络配置。

## 新入口及最小路径适配

`realworld/deployment/pc3.launch.py` 编排原 `H1_2_bridge` 和原 `grasp/run.sh`。`pc5.launch.py` 编排原三相机脚本（显式 --right --head --left）、原 pc5.sh 的 hands/lidar 入口及原 tracker.launch.py。

两份 launch 的参数解析已通过；PC5 远端也已通过 --show-args。运控总 launch 已按用户新分工改名 pc3.launch.py，原 bridge 和 grasp/run.sh 名称不变。没有执行完整 launch：PC3 尚未做带电运控联调，PC5 GPU 环境未就绪、设备未接入。

`activate_ros2.sh` 增加 H1_ROS_ENV 路径覆盖以加载机器人 Conda 环境；用户另已批准用 Conda 激活和 CONDA_TOOLCHAIN_HOST 编译器前缀进行 ARM 适配，未设置时继续本机 Pixi/x86 默认。PC3 Conda 没有自动设置前缀，pc3.launch.py 显式配置 aarch64-conda-linux-gnu；网卡 eth10，外部 bridge 工作区 /home/unitree/humanoid_bridge_ws。`grasp/run.sh` 仅增加 H1_POSE_TRACKER_WORKSPACE 路径覆盖；未设置时保持原电脑路径。

用户已批准并应用 `foundationpose_engine` 参数：原 tracker.launch.py / pose_tracker_node.py 默认 tensorrt；PC5 总 launch 默认 torch，复用现成 TorchNetworks。PC5 另按批准设置原有 POSE_TRACKER_SAM2_COMPILED=0 开关，兼容改动见下文。未修改模型、权重和话题。

## 已保存的文件

- PC5 当前任务源码：`/home/unitree/sim/newton_h1_2_scene`。
- PC5 当前识别源码：`/home/unitree/pose_tracker_ros2`。
- PC5 原识别权重：`/home/unitree/.cache/pose-tracker-core/objects/weights`，约 423 MB；没有迁移本机 GPU 专属 TensorRT engines。
- 运控环境包临时中转（PC4 旧方案预备，PC3 为 ARM，不能使用）：`/home/unitree/h1_onboard_staging/h1-control-env-20261208.tar.gz`，SHA256 `89b901383b890211cad2ad461a11c9da82bdcaa14c20fdb9f766948cccc6edc8`，本机与远端一致。该包为 x86_64，不能在 PC5 上运行。
- 外部 bridge 运行包中转（PC4 旧方案预备，PC3 为 ARM，不能使用）：`/home/unitree/h1_onboard_staging/h1-bridge-runtime-20261208.tar.gz`。只复制已有安装、参数和 Python 客户端；只在临时安装副本中替换目标路径与 ELF RPATH，不复制 bridge C++ 实现，不修改原 bridge 工作区。
- 当前程序初始包：PC5 `/home/unitree/h1-onboard-programs-20261208.tar.gz`。批准后的后端参数改动已单独同步至源文件；后续以已同步源码为准。

运控环境源为原 Pixi 前缀，已通过当前 `run.sh --check`（339→12、CPU 50 Hz、共同任务加载）后打包。Conda 记录与现有 pip 包有版本覆盖且部分原下载缓存已清理，conda-pack 使用 ignore-editable-packages / ignore-missing-files 保留实际现有环境文件。必须在目标运控机器解包、conda-unpack 后复验，不得将该迁移包视为已完成可重定位验收。

原外部 bridge HEAD 仍为 fdf89e9；原参数文件存在本次任务前已有的 4 行差异，本次保留，没有覆盖或回退。

## GPU 适配已批准，安装进行中

电脑现有 GPU 环境为 Python 3.12 / x86_64 / torch 2.14.1 / TensorRT 11.3 cu13 / Warp 1.18 / nvdiffrast 0.4。PC5 的 JetPack 5.1.1 不能直接复用这些二进制。

源码还存在两个与旧栈相关的地方：

1. 即便选择 torch，FoundationPose 的 engine.py 仍在模块级导入新版 TensorRT 工具，后者初始化 BF16/INT64 类型。因此仅增加选择参数并不等于 ARM 环境已可运行。候选方案是在真正进入 TensorRT 路径时才导入它。
2. SAM2 代码设置较新版本的 torch._inductor.config.deterministic；PyTorch 2.5/2.8 无此字段。现有 compiled=False 还需传给注意力子模块，才能完整遵循已有的关闭编译开关。

用户已批准上述两项兼容改动及 PC5 关闭 SAM2 编译；补丁已应用并同步 PC5。默认 tracker 仍为 TensorRT，PC5 选择 Torch。

用户已批准的候选依赖路线（尚未完成 GPU 构建/实机验证）：保留 JetPack 5.1.1 与系统 Ubuntu，不刷机；旁装 CUDA 12.2 Toolkit 与 NVIDIA Jetson CUDA upgrade 兼容层，在独立 Python 3.12 / ROS Humble ARM 环境构建 PyTorch 2.5.1、torchvision 0.20.1、现有 nvdiffrast 0.4 / Warp 1.18 的 ARM 版本，复用原 SAM2 1.0 纯 Python wheel 和原权重。兼容性以原生构建和实机推理为准；任何进一步源码逻辑适配仍先征求用户意见。不得拿桌面 CUDA wheel 或 x86 wheel 直接装到 PC5。

独立 pose_tracker 环境已创建（Python 3.12.16），原 pose_tracker_msgs、pose_tracker_ros、pose_tracker_bringup 已在 ARM 上构建通过，rclpy 与 AddObject 接口导入通过。原项目基础 Python 依赖已安装。PyTorch v2.5.1（含子模块）、vision v0.20.1、Warp v1.18.0、nvdiffrast v0.4.0 源码已下载，Warp 官方 LLVM SDK 已预取。CUDA 12.2 旁装已完成，系统默认 /usr/local/cuda 已恢复为 11.4；独立环境通过 CUDA 12.2 compat 驱动执行 cuInit 成功并识别 Orin。安装日志为 /home/unitree/h1_onboard_staging/cuda122-install-20261208.log。PyTorch CMake 配置已通过，补齐 CUDA NVML 开发头文件后继续原生编译；日志为 /home/unitree/h1_onboard_staging/pytorch-build-20261208.log。Warp 默认 CPU LLVM SDK 不兼容 Ubuntu 20.04 的 glibc；已用原构建器 --no-standalone（只构建 CUDA）及系统 GCC9 重试，无源码补丁。CUDA 12.2 自带 CUB 缺少 Warp 使用的 DeviceSelect::FlaggedIf，已获取 NVIDIA CCCL v2.8.2（含此 API），仅通过 NVCC_PREPEND_FLAGS 添加用户目录头文件路径继续构建，不替换系统头文件；日志 /home/unitree/h1_onboard_staging/warp-cccl-build-20261208.log。尚未完成模型推理，不能宣称识别可用。

参考：[NVIDIA JetPack 5.1.1 基线](https://docs.nvidia.com/jetson/jetpack/5.1.1/release-notes/index.html)、[Jetson CUDA 升级包](https://docs.nvidia.com/cuda/archive/12.2.0/pdf/CUDA-For-Tegra-AppNote.pdf)、[PyTorch 历史配套版本](https://docs.pytorch.org/get-started/previous-versions/)、[SAM2 要求](https://github.com/facebookresearch/sam2/blob/main/INSTALL.md)。这些资料支持候选方向，不代表该项目在 PC5 已验证通过。

## 下一步

1. PC3 环境、原 bridge 与消息接口已完成，原 run.sh --check 全部通过（339→12，50 Hz，CPU 最高 1.49 ms；allow_waist=True）。两份运行示教覆盖 YAML 的 grasp_pose 已改为原加载器支持的项目相对路径，未改示教内容。尚未完整启动带电运控。新 launch 的 IK 默认值已校正为现有配置的 solve_then_interpolate。
2. GPU 兼容补丁和候选依赖路线已获批准；pose_tracker Conda Python 3.12.16 / Humble ARM 环境已创建、rclpy 导入通过。官方 CUDA 源完成旁装（0 升级、37 新包、0 删除），GPU 驱动初始化通过；固定版本源码均已获取，PyTorch 正在编译，尚未完成推理验收。
3. 设备接入 PC5 后读取实际序列号/串口/雷达配置，三相机默认全部启动；复用现有检查与验收方式，不擅自增加启动门控、自启、重启或抓取逻辑。
4. 两机与 GPU 验收通过后，电脑切为只读可视化。未新增 tmux 守护、开机服务或自动使能。

安装期间 PC5 没有外网默认路由，通过本次 SSH 回环转发 127.0.0.1:18080 使用电脑现有 127.0.0.1:7897 代理下载；该临时转发不写入运行入口，结束安装后应关闭。PC3 安装使用同样的独立 SSH 回环转发。

## 启动命令

PC3 运控（软件与离线验收通过；真机启用仍遵循原操作流程）：

```bash
ssh unitree@192.168.123.163
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate h1_control
ros2 launch /home/unitree/sim/newton_h1_2_scene/realworld/deployment/pc3.launch.py
```

PC5 总入口（GPU 构建及设备接线尚未验收，当前不可视为全部可用）：

```bash
ssh unitree@192.168.123.165
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate pose_tracker
ros2 launch /home/unitree/sim/newton_h1_2_scene/realworld/deployment/pc5.launch.py
```

## 2026-12-09 续装

PC5 上次日志在 PyTorch 248/1646 处截断，Warp CCCL 构建日志也直接截断；再次连接时系统刚启动约 4 分钟且时钟回到 1970 年。没有保存上一轮启动日志，无法判定具体的断电/重启原因；续编阶段未记录新的编译错误。此前 nvml.h 的报错属于已补齐头文件前的旧记录。

已复用原 connect_pc5.sh 对时，继续使用原依赖版本、原源码、系统 GCC9 和已准备的 NVML/CCCL 头文件。PyTorch 复用原产物，Ninja 显示剩余 1398 项；Warp 使用原 --no-standalone / --no-use-libmathdx 参数。两项以 nohup 单次构建任务运行以脱离 SSH，不增加任何运行入口检查、自动重启、守护或算法逻辑。新日志：/home/unitree/h1_onboard_staging/pytorch-build-20261209.log 和 warp-build-20261209.log。

Warp 1.18 已在 2026-12-09 编译并安装完成：原 build_lib.py 使用 CUDA 12.2、系统 GCC9、CCCL v2.8.2 头文件及原 --no-standalone / --no-use-libmathdx 参数，无源码变更。生成当前平台原生 wheel：/home/unitree/h1_gpu_build/warp/dist/warp_lang-1.18.0-py3-none-linux_aarch64.whl。CUDA 初始化、设备分配与数据回读通过；原 warp.tests.test_launch.test_launch_cmd 在 cuda:0 上通过，实际核函数编译约 2.17 秒，识别 Orin sm_87。PyTorch 仍在续编，不能据此宣称整套识别已可用。

Warp 完成后，正常中断 PyTorch 的 2 任务 Ninja 构建，并复用产物以 MAX_JOBS=4 / CMAKE_BUILD_PARALLEL_LEVEL=4 续编；其他选项与源码不变。旧 pytorch-build-20261209.log 的末尾中断属于此次主动调整，不是新的编译兼容错误。当前构建脚本 /home/unitree/h1_onboard_staging/h1_pc5_build_torch_20261209.sh，当前日志 /home/unitree/h1_onboard_staging/pytorch-build-j4-20261209.log；通过 nohup 单次运行，未添加运行期守护逻辑。

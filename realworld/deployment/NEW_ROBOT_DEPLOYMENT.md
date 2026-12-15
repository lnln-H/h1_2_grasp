# 新机器人 PC3 / PC5 部署：网络来源与本地资产

> 本文记录既有部署脚本和安装流程；新任务目录与分离启动架构尚需现场核对。当前运行步骤以[日常启停](DAILY_STARTUP_TMUX.md)为准。

整理日期：2026-12-10。两台机载电脑按现有同型号 H1-2 的初始配置部署：ARM64、Ubuntu 20.04、L4T R35.3.1、用户 `unitree`。PC3 负责运控，PC5 负责相机、灵巧手、雷达和识别；机器人通信网卡统一为 `eth10`。两台机器人电脑不直接联网，通过笔记本提供网络。日常操作见 [tmux 启停流程](DAILY_STARTUP_TMUX.md)。

本文记录来源、配置和已验证结果；**已有项目、模型和本地编译产物直接使用或传输，不另做整环境压缩包**。网络来源固定版本后再使用，避免每次安装默认分支的不同版本。当前没有在干净新机器人上完整验证从零部署，也没有验证本次设备实流或带电抓取。

## 一键部署入口

笔记本交互终端中指定新机器的两个 SSH 地址：

```bash
bash /home/lnln/sim/newton_h1_2_scene/realworld/deployment/deploy_new_robot.sh \
  both unitree@新PC3地址 unitree@新PC5地址
```

也可使用 `pc3 unitree@地址` 或 `pc5 unitree@地址` 单独安装。部署时只需要笔记本和新机器人，**不需要连接原机器人**。笔记本需要 `rsync`、可用的 HTTP 代理、项目源码以及本地模型和驱动文件；目标机器需要 `unitree` 的 SSH 密钥、sudo 密码和 `rsync`。代理端口默认 7897，可通过 `H1_LAPTOP_PROXY_PORT` 修改。目标同名目录、CUDA 12.2 或系统配置冲突时会停止，不覆盖。

脚本依次对时、从网络安装环境和原 bridge、传输笔记本现有专用资产并执行离线检查，不启动运控或手部动作。笔记本的特殊驱动文件位于 `/home/lnln/sim/deployment_packages/h1_robot_assets/`，模型直接复用 `/home/lnln/pose-tracker-weights/`，不制作整环境压缩包。PC5 安装后需要在 `/home/unitree/h1_deployment/site.env` 填写实际相机序列号和串口，并重新登录以生效 `dialout` 组。失败后已安装的文件和 `~/h1_new_robot_setup` 保留；排查后由使用者决定如何处理，脚本不会自动删除或覆盖。两台新机上的完整端到端部署尚未验证。

## 1. 网络与基础条件

宇树 [H1/H1-2 官方产品页](https://www.unitree.com/cn/h1/)将用户开发电脑和扩展计算单元列为可选配置。现有 PC3 为 ARM64 Jetson，PC5 为 Orin NX 16 GB；这份流程以现有两台机器记录的相同系统为基线。两机使用 ROS Domain 0 和 CycloneDDS；不要更改平台其他网络配置。`eth10` 用于机器人通信，IP 使用机器人原有配置。

1. 笔记本能 SSH 到两机，能访问 GitHub、conda-forge、RoboStack、PyPI 和 NVIDIA 软件源。示例为 PC3 `unitree@192.168.123.163`，PC5 `unitree@192.168.123.165`。
2. 先通过原有入口分别对时（需按提示输入机器人 sudo 密码）：

   ```bash
   H1_ROBOT_SSH=unitree@192.168.123.163 bash /home/lnln/sim/newton_h1_2_scene/realworld/connect_robot.sh --sync-only
   H1_ROBOT_SSH=unitree@192.168.123.165 bash /home/lnln/sim/newton_h1_2_scene/realworld/connect_robot.sh --sync-only
   ```

3. 笔记本已有 HTTP 代理 `127.0.0.1:7897` 时，分别在笔记本终端建立临时反向转发，按机器分别执行；保持各 SSH 会话运行：

   ```bash
   ssh -N -o ExitOnForwardFailure=yes -R 18080:127.0.0.1:7897 unitree@192.168.123.163
   ssh -N -o ExitOnForwardFailure=yes -R 18080:127.0.0.1:7897 unitree@192.168.123.165
   ```

   在对应机器人另开 SSH 会话，设置 `http_proxy` 和 `https_proxy` 为 `http://127.0.0.1:18080`。笔记本代理端口若不同，修改左侧转发命令末尾的 `7897`。测试 `curl -I https://github.com`；`sudo apt` 不一定继承代理变量，应使用 APT 的 `Acquire::http::Proxy`、`Acquire::https::Proxy` 显式指定。安装结束后退出转发会话。

现场已验证 PC5 可通过上述转发访问 GitHub 和 NVIDIA；两机隔离环境已从 conda-forge、RoboStack 和 PyPI 重建。下载大量依赖取决于笔记本网络，可能耗时较长。

## 2. 软件来源和版本

| 组件 | 来源或本地位置 | 当前基线 |
| --- | --- | --- |
| Miniforge | [conda-forge/miniforge](https://github.com/conda-forge/miniforge/releases/tag/26.9.4-2) | ARM64 安装器 `Miniforge3-26.9.4-2-Linux-aarch64.sh`；SHA256 `1adf18b530e4ffb00886ce6d5bd2eb1fa6311d2f14709b13bd154d8cd98d94c8` |
| ROS/Python Conda 包 | conda-forge、[RoboStack Humble](https://prefix.dev/channels/robostack-humble) | 两机均 Python 3.12、ROS 2 Humble、CycloneDDS；下文锁文件包含具体包 URL |
| 外部 humanoid bridge | [DFKI-SAIROL/humanoid_bridge](https://github.com/DFKI-SAIROL/humanoid_bridge) | 原始 Git 基线 `fdf89e9862e580615136fef1856211f36340ee25`；放在独立工作空间，不将 bridge C++ 源码或构建器复制进任务项目 |
| PC5 RealSense SDK | [realsenseai/librealsense](https://github.com/realsenseai/librealsense) | 2.58.3，提交 `dfd6aa91250f5c31521d72d627865417989bb4e7` |
| PC5 RealSense ROS | [realsenseai/realsense-ros](https://github.com/realsenseai/realsense-ros) | 4.58.4，提交 `9a11121700cb4780e273e34141f6402fe184321d` |
| PC5 图像转换 | [vision_opencv-release](https://github.com/ros2-gbp/vision_opencv-release) | cv_bridge 3.2.1，提交 `60cdf474334fe326efc60de14b0f150ec4844b97`；使用现有 OpenCV 兼容补丁 |
| PC5 雷达 | [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2)、[livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) | MID-360；现有源码缺少 Git 元数据，具体提交需从上游记录或供应资料补齐，不能把当前默认分支视为已固定 |
| PC5 灵巧手 | [unitreerobotics/dfx_inspire_service](https://github.com/unitreerobotics/dfx_inspire_service)、[unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2) | 当前 `inspire_h1` 对应 RH56DFX；现有 PC5 源码提交尚未核实 |
| PC5 识别程序 | 本机 `/home/lnln/pose_tracker_ros2`，上游 [TJ-ROLI/pose_tracker_ros2](https://github.com/TJ-ROLI/pose_tracker_ros2) | 与任务项目配套，PC5 使用 Torch 后端、`POSE_TRACKER_SAM2_COMPILED=0` |
| PC5 CUDA | [NVIDIA CUDA 官方仓库](https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2004/arm64/) | JetPack 5 的 CUDA 12.2 升级兼容层与工具包；保留系统 CUDA 11.4 默认选择。NVIDIA 对升级方案的说明见[官方文档](https://developer.nvidia.com/blog/simplifying-cuda-upgrades-for-nvidia-jetson-users/) |
| PC5 GPU 框架 | 本机现有 ARM 原生 wheel | Torch 2.5.1、torchvision 0.20.1、Warp 1.18、nvdiffrast 0.4；使用与 ARM / Python 3.12 / CUDA 12.2 匹配的产物，不能使用笔记本 x86 wheel |

精确依赖列表位于本目录的 `robostack_locks/`：`pc3-conda-explicit.txt`、`pc5-conda-explicit.txt` 是已从实际环境导出的网络包地址，`pc3-pypi-network.txt`、`pc5-pypi-network.txt` 是 Python 包版本，`cuda-packages.txt` 是已安装的 37 个 NVIDIA 包的精确版本。按需传输这些小清单即可。`pc5` 清单还包含 `colcon-notification==0.2.15` 和 `notify2==0.3.1`，与现有 colcon-core 兼容；PC3 同样补齐。

## 3. PC3：控制环境与 bridge

1. 从 Miniforge 官方发布页下载安装器到 PC3，核对上述 SHA256，安装到 `/home/unitree/miniforge3`。通过笔记本网络运行 Conda：

   ```bash
   source /home/unitree/miniforge3/etc/profile.d/conda.sh
   conda create -y -n h1_control --file /path/to/pc3-conda-explicit.txt
   conda activate h1_control
   python -m pip install --no-deps -r /path/to/pc3-pypi-network.txt
   python -m pip check
   ```

   两个清单可以从笔记本直接 `scp`，不需要下载环境归档。`--no-deps` 是为了不让 pip 擅自替换已锁定的 Conda 依赖；清单必须成套使用。
2. 将原 bridge 作为**外部工作空间**准备在 `/home/unitree/humanoid_bridge_ws`，使用其上游原始构建流程和对应 H1-2 参数。已有同基线的外部工作空间可直接传输；如重新构建，使用原项目提供的设置，`BUILD_BOOSTER_T1=OFF`、`BUILD_AGIBOT_X2=OFF`。本任务项目不复制 bridge C++、补丁或构建器。其他已构建外部工作空间通过 `H1_BRIDGE_WORKSPACE` 明确指定。
3. 准备 `pose_tracker_ros2` 已构建消息接口、`/home/unitree/sim/newton_h1_2_scene` 任务项目、策略及对应机器人配置。项目源码和资产直接从笔记本或已有机器同步，不复制笔记本的 `.pixi`、`.venv`、`build` 或 x86 安装空间。按目标 ARM 环境构建/安装消息接口。
4. 配置 `config/pc3.yaml` 的 bridge、tracker、`h1_control` 路径和 `interface: eth10`；加载外部 bridge 参数，保持现有限位、数值和命令所有权检查。
5. 调用 `realworld/grasp/run.sh --check` 做不带电离线检查，再按日常流程验证真机控制。现有记录中策略输入 339、输出 12、50 Hz。

## 4. PC5：识别、驱动与设备

### 4.1 单一业务 Conda 环境

安装 Miniforge 后，将对应两个小清单从笔记本传到 PC5，通过转发网络执行：

```bash
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda create -y -n pose_tracker --file /path/to/pc5-conda-explicit.txt
conda activate pose_tracker
python -m pip install --no-deps -r /path/to/pc5-pypi-network.txt
```

再使用现有 ARM 专用产物安装 Torch、torchvision、Warp、nvdiffrast 和 SAM2，保持与当前 CUDA / ABI 匹配：Torch wheel 在笔记本 `/home/lnln/sim/deployment_packages/torch_orin_cp312_cuda122/`，torchvision、Warp 和已安装的 nvdiffrast 文件在笔记本 `/home/lnln/sim/deployment_packages/h1_robot_assets/`，SAM2 wheel 在笔记本 `/home/lnln/pose_tracker_ros2/core/wheels/`。直接复用需要的本地文件，不另打包整个环境；wheel 使用 `python -m pip install --no-deps /实际路径/文件.whl`。安装 `pose_tracker_ros2` 源码及 ROS 工作空间，保留其 core 源码路径与原权重；运行 `python -m pip check`。

**PyAV 提示：** 当前精确清单中的 `av==19.0.1` 已被 PyPI 标记撤回，原因涉及特定自定义声道布局的音频解码内存错误。它是现有环境的锁定值；替换为 19.0.2 或更高版本前需在目标环境重新验证，不应静默改变已验证基线。

### 4.2 NVIDIA CUDA

当前 PC5 安装的是 NVIDIA 官方 CUDA 12.2 组件，**不是通过复制 `/usr/local/cuda-12.2` 目录安装**。使用 NVIDIA 官方 `cuda-keyring_1.1-1_all.deb` 添加 Ubuntu 20.04 ARM64 仓库，再按 `cuda-packages.txt` 中 37 个精确版本安装；APT 通过前述 `127.0.0.1:18080` 代理访问网络，先模拟安装并确认没有意外升级或移除系统包。官方 keyring SHA256 为 `2f8d556a140f7ca008d20439f04a3c683225cef2d140ad726b854467f386117a`。安装前记录 `/usr/local/cuda` 的原有 alternatives 目标，结束后恢复原选择；独立环境显式使用 CUDA 12.2：

```text
CUDA_HOME=/usr/local/cuda-12.2
CUDA_PATH=/usr/local/cuda-12.2
CUDACXX=/usr/local/cuda-12.2/bin/nvcc
LD_LIBRARY_PATH=/usr/local/cuda-12.2/compat:/usr/local/cuda-12.2/lib64:/home/unitree/miniforge3/envs/pose_tracker/lib
TORCH_CUDA_ARCH_LIST=8.7
```

这些是当前 Jetson 环境的用户态设置；不可将 CUDA 目录与桌面 x86 版本混用。保留 JetPack 的底层 NVIDIA 驱动和系统 CUDA 默认选择。

### 4.3 相机、雷达与灵巧手

- **RealSense：** 从上述官方仓库取固定 SDK / ROS 提交，在 `pose_tracker` 环境编译安装 SDK，然后在 `/home/unitree/sensor_py312_ws` 构建 RealSense ROS、`cv_bridge`、Livox ROS 及 Unitree 消息。现有已验证构建过程位于 PC5 `/home/unitree/h1_onboard_staging/h1_pc5_rebuild_sensors_py312.sh`，其路径与代理地址是现场值，使用前需核对；cv_bridge 补丁在本目录的 `robostack_locks/ros2-cv-bridge.patch`。SDK 使用 `FORCE_RSUSB_BACKEND=ON`、Python 3.12，不改相机固件。
- **Livox：** 用官方 SDK2 和 ROS 驱动源码；`MID360_config.json` 要与现有雷达和 PC5 网段相符。ROS 插件实际依赖 `liblivox_lidar_sdk_shared.so`，安装到 `pose_tracker/lib` 或通过正确的运行时路径提供，并用 `ldd` 检查。当前机器原始版本的两个仓库提交号待查，不能擅自宣称已经锁定。
- **Inspire：** 使用宇树官方 RH56DFX 服务和 SDK2，记录 `inspire_h1` 及其 Boost、spdlog、CycloneDDS 动态库。确认串口、`dialout` 组和实际手型；不要以测试环境启动动作示例代替静态检查。
- **设备权限：** 原 PC5 使用 RealSense USB 规则 `/etc/udev/rules.d/60-h1-realsense.rules`、`dialout` 组，以及 `/etc/sysctl.d/90-h1-camera-dds.conf` 中的 `net.core.rmem_max` / `wmem_max` 各 16777216。可直接核对并复用现场已有规则；安装后重新登录使组生效，重新加载规则并按需重新连接相机。
- **现场配置：** `realworld/deployment/config/pc5.yaml` 的网卡为 `eth10`；设备配置模板为 `config/pc5-devices.env.example`，供 `pc5.sh` 读取。填写右腕和头部相机的实际序列号、手部串口和雷达配置路径。当前 PC5 总 launch 启动右腕和头部相机。

### 4.4 程序、模型和标定

任务项目放在 `/home/unitree/sim/newton_h1_2_scene`，识别项目放在 `/home/unitree/pose_tracker_ros2`；从笔记本已有项目同步，并在目标 ARM 环境构建安装。FoundationPose / SAM2 原权重直接使用笔记本 `/home/lnln/pose-tracker-weights/` 中的现有文件，不需要原机器人在线。纸盒、银色物块网格需在 PC5 项目中可读。

PC3 和 PC5 的 tracker 代码需要同时支持 `H1_SCENE_ROOT` 的相对网格路径；已有 PC5 tracker 曾缺少该支持，应更新源码及对应安装空间。抓取示教路径应使用项目相对路径；标定和示教必须与实际机器人相匹配，不能因为软件环境一致就假定机械标定一致。

## 5. 验证顺序与当前结果

1. 两机检查 `uname -m`、L4T、`eth10`、`python -m pip check`；PC3 执行原 `run.sh --check`。2026-12-10 网络重建 PC3 隔离环境后，该检查通过，未发送控制命令。
2. PC5 检查 `pc5.sh check`、ROS 包和相机/雷达插件 `ldd`；在 `pose_tracker` 环境运行 GPU、模型权重与合成输入测试。2026-12-10 网络重建的隔离环境已通过 CUDA / cuDNN、Warp、nvdiffrast、FoundationPose 和 SAM2 合成测试；传感器库检查通过。此结果不等于设备实流或目标机完整恢复验收。
3. 设备接好后核对相机序列号并检查 RGB-D，检查手部状态和雷达点云，再检查 PC3/PC5 话题和识别服务。最后按既定安全与停控流程联调；启动过程见 [tmux 流程](DAILY_STARTUP_TMUX.md)。

目前尚未在干净新机器人上完成端到端安装测试，不能将已有环境测试等同于新机一键部署验收。

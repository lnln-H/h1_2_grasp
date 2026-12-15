# 真机环境

完整启动见[PC3 / PC5 日常启停](../deployment/DAILY_STARTUP_TMUX.md)。本目录只加载已有 ROS 环境和外部 bridge 安装；不复制、修改或编译 bridge。

## PC3 运控

日常通过 `pc3.launch.py` 启动。该入口显式设置下列已有覆盖值，再调用环境脚本和 `grasp/run.sh`：

| 变量 | 当前默认值 |
| --- | --- |
| `H1_ROS_ENV` | `/home/unitree/miniforge3/envs/h1_control` |
| `CONDA_TOOLCHAIN_HOST` | `aarch64-conda-linux-gnu` |
| `H1_BRIDGE_WORKSPACE` | `/home/unitree/humanoid_bridge_ws` |
| `H1_POSE_TRACKER_WORKSPACE` | `/home/unitree/pose_tracker_ros2`，只加载已有消息接口 |
| `UNITREE_NETWORK_INTERFACE` | `eth10` |

PC5 驱动和识别分别由 `pc5_drivers.launch.py`、`pc5_foundationpose.launch.py` 启动，使用 PC5 已有环境，不使用控制电脑的 x86 Pixi 前缀。设备参数在 `pc5.yaml` 和 PC5 驱动的 `site.env`；识别清单 `pc5_tracker.yaml` 的路径相对 PC5 项目根目录解析。Laptop 的 `laptop.sh` 使用本机 `site.env` 网卡和 tracker 消息接口，只运行画框或查看器。具体路径、模式及启动顺序见日常文档。

## 控制电脑

日常只需 `bash realworld/deployment/laptop.sh viewer`。手动加载时，在项目根目录执行：

```bash
source realworld/env/activate_ros2.sh
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export UNITREE_NETWORK_INTERFACE=enxec1ac310d01d  # 按实际网卡修改
source realworld/env/setup_unitree.sh
```

未设置 `H1_ROS_ENV` 时复用项目已有 Pixi 环境。使用其他已构建 bridge 时，在 source 前设置 `H1_BRIDGE_WORKSPACE=/实际工作空间`。既有 `.pixi/`、`.venv/` 和外部 `install/` 不属于历史输出清理范围。

设置 `H1_BRIDGE_WORKSPACE` 后，真机程序也从该工作空间的 `src/humanoid_bridge/robot_bridge/params/H1_2_config.yaml` 读取关节限位；该参数文件须与实际启动的 bridge 一致。

仿真另开终端加载 `scripts/activate_newton_ros.sh`、domain 25 和本机通信，不加载本目录的网卡脚本。

## 硬件与环境加载逻辑

PC5 `pc5_drivers.launch.py` 通过配置的驱动目录执行 `pc5.sh cameras --right --head`、`pc5.sh hands` 和可选 `pc5.sh lidar`；具体相机序列号、串口和雷达设置由现场驱动配置决定。`pc5_foundationpose.launch.py` 单独激活 PC5 tracker 环境、加载其安装空间并绑定右腕 RGB、对齐深度和相机内参。两者独立运行和停止；不会自动互相重启。

PC3 `grasp/run.sh` 先加载 `activate_ros2.sh`：选择 `H1_ROS_ENV` 或项目 Pixi、清除冲突的旧 ROS 路径并设置 CycloneDDS；存在 tracker 安装空间时加载其接口，随后 `setup_unitree.sh` 通过 `H1_BRIDGE_WORKSPACE` 加载外部 bridge 安装并设置项目 Python 路径。设备配置/驱动就绪由各机日志和控制侧检查确认，不由环境加载成功推断。现场 ROS domain 和网卡须一致，图像与关节匹配依赖时钟同步。

PC3 第二终端单独运行示教保存服务时，`pc3.launch.py` 注入的变量不会传到该终端；先按[示教文档](../grasp/TEACHING.md)设置环境，不能只执行 `conda activate h1_control`。

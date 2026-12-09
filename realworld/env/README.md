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

PC5 驱动和 tracker 由 `pc5.launch.py` 加载其已有环境，不使用控制电脑的 x86 Pixi 前缀。

## 控制电脑

日常只需 `bash realworld/deployment/laptop.sh viewer`。手动加载时，在项目根目录执行：

```bash
source realworld/env/activate_ros2.sh
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export UNITREE_NETWORK_INTERFACE=enxec1ac310d01d  # 按实际网卡修改
source realworld/env/setup_unitree.sh
```

未设置 `H1_ROS_ENV` 时复用项目已有 Pixi 环境。使用其他已构建 bridge 时，在 source 前设置 `H1_BRIDGE_WORKSPACE=/实际工作空间`。既有 `.pixi/`、`.venv/` 和外部 `install/` 不属于历史输出清理范围。

仿真另开终端加载 `scripts/activate_newton_ros.sh`、domain 25 和本机通信，不加载本目录的网卡脚本。

# PC3 / PC5 部署导航

当前分工为 PC3 运控、PC5 传感器与识别、笔记本人工框选与只读可视化。**日常操作以 [tmux 启停流程](DAILY_STARTUP_TMUX.md) 为唯一完整启动说明。**

## 按电脑选择配置

PC3 和 PC5 的 launch 默认分别读取 `config/pc3.yaml`、`config/pc5.yaml`。换电脑时复制相应文件并修改外部工作空间、Conda、驱动和网卡；通过 `H1_DEPLOYMENT_CONFIG` 选择配置文件，或继续用 launch 参数覆盖单项。文件中的相对路径以本项目根目录为基准，`~` 指运行 launch 用户的主目录。例如：

```bash
export H1_DEPLOYMENT_CONFIG=/path/to/pc3-machine.yaml
ros2 launch /path/to/newton_h1_2_scene/realworld/deployment/pc3.launch.py
```

笔记本 `laptop.sh` 和 PC5 设备 `pc5.sh` 可通过 `H1_SITE_CONFIG` 选择各自的 Bash 配置，模板为 `config/laptop.env.example` 和 `config/pc5-devices.env.example`。不设置时沿用脚本旁的 `site.env`，原现场配置不会被覆盖。PC5 总 launch 调用的 `pc5.sh` 位于配置的驱动目录；如指定 `H1_SITE_CONFIG`，该路径必须在 PC5 上可读。

Laptop 可通过 `bash realworld/deployment/laptop.sh manual` 启动画框窗口；SAM2 和 FoundationPose 在 PC5。PC3 选择任务并发送物体 ID，PC5 根据 `config/pc5_tracker.yaml` 解析本地 mesh，Laptop 不输入 ID 或路径。每次观察通过当前请求标识关联画框。完整逻辑见[视觉链路](../grasp/PERCEPTION.md)。

此协议需要同时部署更新后的 PC3、PC5 项目和 PC5 `pose_tracker_ros2` 安装空间；运行中的进程不会自动重新加载。切换前按现场流程停控、处理支撑，避免同时运行多套 bridge、运控或 tracker。

| 文件 | 用途 |
| --- | --- |
| [DAILY_STARTUP_TMUX.md](DAILY_STARTUP_TMUX.md) | 两机对时、启动、遥控、日志、重连和停机 |
| [ONBOARD_DEPLOYMENT.md](ONBOARD_DEPLOYMENT.md) | 历史安装过程、环境约束和当时的验收记录 |
| [NEW_ROBOT_DEPLOYMENT.md](NEW_ROBOT_DEPLOYMENT.md) | 既有安装脚本说明；新架构部署前须核对 |
| [deploy_new_robot.sh](deploy_new_robot.sh) | 在笔记本联网部署新机器的 PC3 / PC5；使用说明见新机器人部署文档 |
| [pc3.launch.py](pc3.launch.py) | 编排外部原 bridge 与 `realworld/grasp/run.sh` |
| [pc5_drivers.launch.py](pc5_drivers.launch.py)、[pc5_foundationpose.launch.py](pc5_foundationpose.launch.py) | 分别启动 PC5 驱动和 SAM2 / FoundationPose；`pc5.launch.py` 为旧组合入口 |
| [../connect_robot.sh](../connect_robot.sh) | 通用连接与对时入口；用 `H1_ROBOT_SSH` 指定 PC3 / PC5，在笔记本交互终端执行 |
| [laptop.sh](laptop.sh) | `manual` 启动画框，`viewer` 启动只读查看器；分别运行 |
| [pc5.sh](pc5.sh) | PC5 原驱动安装目录中的启动脚本来源；总 launch 调用远端已有 `/home/unitree/h1_deployment/pc5.sh` |
| [site.env.example](site.env.example) | 部署参数模板；现有 `site.env` 和远端现场配置保留 |
| [robostack_locks/](robostack_locks/) | 各 ARM 环境的恢复锁文件 |
| [pc5_container/README.md](pc5_container/README.md) | 独立容器方案说明，当前总 launch 使用已有 Conda 环境 |

PC3 launch 默认外部 bridge 工作空间 `/home/unitree/humanoid_bridge_ws`、`h1_control` 环境、`eth10` 网卡、`foot_cartesian`；PC5 默认 `eth10`、tracker `torch` 后端、关闭 SAM2 编译。准确参数以配置和 launch 为准，环境覆盖见[环境加载](../env/README.md)。

日常流程描述现有入口，不表示跨机实流和带电抓取已经验收；安装记录中的历史“进行中”条目应结合其日期和后续记录阅读。本次文档整理没有启动驱动或发送控制命令。

## 历史资料

以下资料保留用于追溯与恢复，不作为当前启动说明，也不表示新的执行授权。

| 资料 | 适用范围 |
| --- | --- |
| [旧控制电脑＋PC4 启动流程](history/LAPTOP_PC4_STARTUP_20261127.md) | 控制电脑运行 bridge / tracker / grasp，PC4 提供相机与手驱动 |
| [PC4 安装记录](PC4_INSTALL_20261127.md) | 当时 PC4 的安装和验收记录，不代表当前可达状态 |
| `pc4.sh`、`pc4.site.env` | 旧 PC4 入口与现场配置，保留兼容和追溯 |

`/home/lnln/sim/deployment_packages/` 中的历史包、校验文件和恢复资产继续保留；原说明中的展开目录仍可用于核对。不要将 x86_64 环境包用于 ARM PC3 / PC5。

旧抓取说明保留在[历史抓取记录](history/GRASP_LEGACY.md)，仅用于追溯；其中参数和运行入口可能过时。

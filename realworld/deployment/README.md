# 真机部署导航

[现有 x86 PC4 左手抓银块启停及代码比对](LEFT_SILVER_BLOCK_STARTUP.md)。新机器人 PC4 若承担原 PC3 的 ARM 运控职责，参照 [tmux 启停流程](DAILY_STARTUP_TMUX.md)中的 PC3 配置，并按新机实际环境调整。

当前分工为 PC3 运控、PC5 传感器与识别、笔记本人工框选与只读可视化。原 PC3 机器的日常操作见 [tmux 启停流程](DAILY_STARTUP_TMUX.md)。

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

日常流程不表示跨机实流和带电抓取已经验收。`pc4.sh`、`pc4.site.env` 保留兼容；历史恢复资产仍在 `/home/lnln/sim/deployment_packages/`，不要将 x86_64 环境包用于 ARM PC3 / PC5。

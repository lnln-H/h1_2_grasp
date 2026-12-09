# PC3 / PC5 部署导航

当前分工为 PC3 运控、PC5 传感器与识别、笔记本只读可视化。**日常操作以 [tmux 启停流程](DAILY_STARTUP_TMUX.md) 为唯一完整启动说明。**

| 文件 | 用途 |
| --- | --- |
| [DAILY_STARTUP_TMUX.md](DAILY_STARTUP_TMUX.md) | 两机对时、启动、遥控、日志、重连和停机 |
| [ONBOARD_DEPLOYMENT.md](ONBOARD_DEPLOYMENT.md) | PC3 / PC5 安装过程、环境约束、已有结果和待验证项 |
| [pc3.launch.py](pc3.launch.py) | 编排外部原 bridge 与 `realworld/grasp/run.sh` |
| [pc5.launch.py](pc5.launch.py) | 编排原三相机、Inspire、Livox 与 tracker 入口 |
| [laptop.sh](laptop.sh) | 当前使用 `viewer` 子命令启动笔记本只读查看器；其他子命令保留兼容旧方案 |
| [pc5.sh](pc5.sh) | PC5 原驱动安装目录中的启动脚本来源；总 launch 调用远端已有 `/home/unitree/h1_deployment/pc5.sh` |
| [site.env.example](site.env.example) | 部署参数模板；现有 `site.env` 和远端现场配置保留 |
| [robostack_locks/](robostack_locks/) | 各 ARM 环境的恢复锁文件 |
| [pc5_container/README.md](pc5_container/README.md) | 独立容器方案说明，当前总 launch 使用已有 Conda 环境 |

PC3 launch 默认外部 bridge 工作空间 `/home/unitree/humanoid_bridge_ws`、`h1_control` 环境、`eth10` 网卡、`solve_then_interpolate`；PC5 默认 `eth10`、tracker `torch` 后端、关闭 SAM2 编译。准确参数以两份 launch 为准，环境覆盖见[环境加载](../env/README.md)。

日常流程描述现有入口，不表示跨机实流和带电抓取已经验收；安装记录中的历史“进行中”条目应结合其日期和后续记录阅读。本次文档整理没有启动驱动或发送控制命令。

## 历史资料

以下资料保留用于追溯与恢复，不作为当前启动说明，也不表示新的执行授权。

| 资料 | 适用范围 |
| --- | --- |
| [旧控制电脑＋PC4 启动流程](history/LAPTOP_PC4_STARTUP_20261127.md) | 控制电脑运行 bridge / tracker / grasp，PC4 提供相机与手驱动 |
| [2026-11-27 离线包说明](history/OFFLINE_PACKAGE_20261127.md) | 旧 ARM PC5 离线恢复包、固定前缀与当时的验收要求 |
| [PC4 安装记录](PC4_INSTALL_20261127.md) | 当时 PC4 的安装和验收记录，不代表当前可达状态 |
| [2026-11-27 现场接手记录](DEPLOYMENT_HANDOFF_20261127.md) | 当时的调查和交付背景 |
| `pc4.sh`、`pc4.site.env` | 旧 PC4 入口与现场配置，保留兼容和追溯 |

`/home/lnln/sim/deployment_packages/` 中的历史包、校验文件和恢复资产继续保留；原说明中的展开目录仍可用于核对。不要将 x86_64 环境包用于 ARM PC3 / PC5。

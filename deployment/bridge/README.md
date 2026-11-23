# Bridge 环境与独立构建

项目环境由根目录 `pixi.toml` 和 `pixi.lock` 管理。
`sairol_ws/src/humanoid_bridge` 保持原始基线，不再在该目录进行项目开发或编译。

```bash
source /home/lnln/sim/newton_h1_2_scene/deployment/bridge/activate_ros2.sh
bash /home/lnln/sim/newton_h1_2_scene/deployment/bridge/build.sh
source /home/lnln/sim/newton_h1_2_scene/deployment/bridge/setup_unitree.sh
```

构建脚本从原始 bridge 的 Git HEAD 导出副本，并应用项目内的 CRC 修复。
副本位于 `outputs/bridge_ws/src/humanoid_bridge`；build、install、log 也位于
`outputs/bridge_ws`。`build.sh --prepare-only` 只准备副本，不编译。

ROS 使用现有 Humble/Python 3.12 环境，编译器来自 Pixi 的 C/C++ 工具链。
脚本只选择 H1-2 所需的 bridge 和 Unitree 消息包，不构建 Booster/Agibot。

日常启动见 [真机使用手册](../README.md)，真机流程见
[抓取部署说明](../grasp/README.md)。

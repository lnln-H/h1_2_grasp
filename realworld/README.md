# 真机运行：PC3 / PC5

当前分工：PC3 `192.168.123.163` 运行外部原 bridge、站立/遥控/抓取；PC5 `192.168.123.165` 运行三相机、Inspire、Livox、FoundationPose/SAM2；笔记本负责对时、SSH 和只读查看器。

**日常启动、遥控和关机统一见 [PC3 / PC5 tmux 启停流程](deployment/DAILY_STARTUP_TMUX.md)。** 顺序为两机对时 → PC5 → PC3 → 笔记本可视化；结束时先按现场流程停控并退出 PC3，再退出 PC5。不要同时在笔记本启动另一套 bridge、tracker 或 grasp。

## 入口与环境

| 设备 | 入口 | 环境与主要配置 |
| --- | --- | --- |
| PC3 | `realworld/deployment/pc3.launch.py` | `h1_control`；外部 bridge `/home/unitree/humanoid_bridge_ws`；网卡 `eth10` |
| PC5 | `realworld/deployment/pc5.launch.py` | 驱动 `ros2_humble`、识别 `pose_tracker`；网卡 `eth10`；设备配置 `/home/unitree/h1_deployment/site.env` |
| 笔记本 | `bash realworld/deployment/laptop.sh viewer` | 已有 Pixi 环境；`realworld/deployment/site.env` 中的实际网卡 |

总 launch 的调用方式、tmux 会话和日志查看方法只在日常流程中维护。PC3 launch 继续调用 `realworld/grasp/run.sh --execute`，默认 `--ik-method solve_then_interpolate`；可通过现有 `ik_method` launch 参数选择插补方式。PC5 launch 调用原驱动入口和 tracker，默认 `foundationpose_engine=torch`、`POSE_TRACKER_SAM2_COMPILED=0`。

真机统一 domain 0、CycloneDDS；仿真另开终端使用 domain 25。环境加载和已有工作空间的路径覆盖见[环境说明](env/README.md)。bridge 本体由外部工作空间提供，本项目不复制或构建 bridge C++ 实现。

## 部署状态

分机部署入口已具备，安装经过与待验证项保留在[机载部署记录](deployment/ONBOARD_DEPLOYMENT.md)。该记录包含不同阶段的安装状态；日常流程按已有“编译完成”反馈整理，仍需确认依赖安装、设备接入、跨机实流和带电控制。文档整理不代表本次完成了这些验收。

旧 PC4 / 控制电脑运行方案与 2026-11-27 离线包见[部署导航的历史资料](deployment/README.md#历史资料)。它们保留用于追溯和恢复，不作为当前日常启动入口。

## 抓取配置与保留数据

当前策略为 `src/h1_2_wbc/assets/standing/policy_model_15919.onnx`，绑定同目录 YAML；输入 339 维、输出 12 腿关节、50 Hz。

| 配置或数据 | 用途 |
| --- | --- |
| `grasp/config.yaml`、`config_silver_block.yaml` | 纸盒/银色物块的硬件、话题、标定与基础 profile 绑定 |
| `grasp/tuning.yaml`、`tuning_silver_block.yaml` | 仅真机调参；当前允许腰 yaw 参与 IK |
| `grasp/tuning_taught.yaml`、`tuning_silver_block_taught.yaml` | 自动加载的有效示教覆盖，与其引用的 `taught/pair_*.json` 成套保留 |
| `outputs/hand_eye_real/session_01/`（项目根目录下） | 当前配置记录的手眼标定来源，保留原始图像与结果 |

详细参数见[真机抓取调参](../docs/grasp_tuning.md)，示教、坐标、反馈和阶段说明见[抓取接口](grasp/README.md)。共同抓取阶段和 IK 继续由 `src/h1_2_wbc/` 实现，真机不另维护一套状态机。

当前真机采用 `attempt_only`，到 `HOLD_UNVERIFIED` 不代表已验证抓牢。已有反馈、几何与接口检查开关以及异常处理策略保持当前配置；运行必需的限位、限速、数值过滤、取消代次和原有命令接口逻辑不因文件整理改变。实际值由启动日志及活动调参文件确认。

[手眼标定](../docs/hand_eye.md) · [只读查看器](visualization/README.md) · [代码架构](../docs/architecture.md)

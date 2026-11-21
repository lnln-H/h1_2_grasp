# 文档索引

日常运行固定下半身抓取或站立抓取，从第一项开始。

| 文件 | 用途 |
| --- | --- |
| [run_standing_grasp.txt](run_standing_grasp.txt) | 两个终端的启动命令、输出和批量运行选项，以及当前 model_8287_nominal 站立策略的用法与验证范围。 |
| [foundationpose_newton.md](foundationpose_newton.md) | FoundationPose 与 Newton 的联调手册。说明站位调整、cuRobo 预检、ROS 话题与服务、定位结果和排查步骤。 |
| [hand_eye.md](hand_eye.md) | DFvision Q12-200-15 棋盘格真机教程，包含 11×8 内角点配置、笔记本与机器人电脑分窗口操作、ROS 采集、数据填写、验证和部署。 |
| [hand_grasp.md](hand_grasp.md) | 独立手部调姿指南。说明如何操作编辑器、保存抓姿、验证接触，以及在整机抓取中加载模板。 |
| [pose_shape_experiment.md](pose_shape_experiment.md) | 物块尺寸和腕部相机观察高度的对照实验。记录配对样本、输出目录和同帧位姿误差分析方法。 |
| [architecture.md](architecture.md) | 项目目录、模块职责和运行产物的速查表。适合查找配置、控制、感知或仿真代码。 |
| [simulation_architecture.md](simulation_architecture.md) | 仿真架构与开发教程。解释控制闭环，并提供最小任务、场景修改和验收示例。 |
| [站立模型接口](../src/h1_2_wbc/assets/standing/README.md) | 当前 model_8287_nominal 的来源、权重校验值、339 维观测布局与腿部动作定义。 |


`tests/` 是日常回归检查。它覆盖物块摆放采样、FoundationPose 与 ROS
桥接的数据和坐标处理，以及任务遇到不可达目标时如何结束。它不会启动
大批仿真，也不包含运行所需的数据。

```bash
PYTHONPATH="$PWD:$PWD/src" .pixi/envs/default/bin/python -m pytest -q
```

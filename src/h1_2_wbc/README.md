# Python 实现库

| 目录 | 职责 |
| --- | --- |
| `tasks/` | 共同抓取状态机、生命周期和观测 TaskState |
| `planning/`、`kinematics/` | 共同运动/插补/模板排序与 IK |
| `control/` | PD 数学与腿部策略推理 |
| `model_builders/`、`assets/` | 模型装配与机器人/场景/策略资源 |
| `perception/` | 位姿几何和手眼标定 |
| `simulation/` | 物理、采样/评估、图像、运行循环和显示适配 |

真机 `realworld/grasp/task_adapter.py` 与仿真适配器调用同一 `tasks/grasp/GraspTask`。
共同库不初始化 ROS、不导入仿真运行器、不推进物理；真实缺少的测量标为不可用。
详细子目录和配置关系见[代码架构](../../docs/architecture.md)。

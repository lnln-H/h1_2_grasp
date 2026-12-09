# 查看器数据接口

仅展示数据，不执行动作。JSONL 每行一个对象，必需 `schema_version:1` 和 `type`；`elapsed` 为共同起点的非负秒数，省略时用本地处理时间。

## 数据类型

| type | 主要字段 |
| --- | --- |
| `body` | `q`、可选 `dq/tau`；按配置关节顺序，默认 27 关节 |
| `hands` | `q`：右六左六原始手部反馈 |
| `body_target`、`hand_target` | `q`：只画目标曲线；手目标为右六左六 `[0,1]` |
| `lidar`、`map`、`path` | `points` 为 N×3，带 `frame_id` |
| `camera` | `side`、`rgb` 为 H×W×3 uint8、`depth` 为米制二维数组 |
| `task`、`control_status` | `state` 或 `text`，只改显示 |
| `tf` | `child_frame`、`static`、`pose` |
| `robot_pose`、`object_pose`、`grasp_pose` | `pose`；物体另含 `object_id`/`size`，抓姿含 `grasp_id` |
| `arm_trajectory` | `trajectory`：名称、关节名、N×M 位置、递增时间、参考帧和 tip_link |
| `attitude` | `quaternion_xyzw`，可选诊断 `rpy`（rad） |

长度 m、角度 rad、力矩 Nm，四元数为 **xyzw**。缺失速度/力矩用 null，不伪造零；关节角必须有限。单位和顺序不从数组长度猜测。
TF 为 parent_from_child；一个 child 只能有一个 parent，拒绝环路与权威冲突。内置 TF 图无历史插值、硬件同步或自动时间失效，不等同 tf2 Buffer。

## Python 与 JSONL 示例

以下为已创建 `dashboard` 上的格式示例，不是实测标定或运动指令：

```python
from h1_2_viewer.spatial_data import Pose, ArmTrajectory

dashboard.tf("odom", Pose("map", [0.2, 0.0, 0.0]), static=True, elapsed=0)
dashboard.robot_pose(Pose("odom", [1.0, 0.0, 1.0]), elapsed=0.1)
dashboard.object_pose("box", Pose("map", [1.4, -0.2, 1.1]), size=[0.085, 0.14, 0.105], elapsed=0.2)
dashboard.grasp_pose("right", Pose("pelvis", [0.4, -0.2, 0.1]), elapsed=0.2)
```

```json
{"schema_version":1,"type":"tf","elapsed":0,"child_frame":"odom","static":true,"pose":{"frame_id":"map","position":[0.2,0,0],"quaternion_xyzw":[0,0,0,1]}}
{"schema_version":1,"type":"hand_target","elapsed":1,"q":[0,0,0,0,0,0,0,0,0,0,0,0]}
```

轨迹使用 `ArmTrajectory(trajectory_id,joint_names,positions,time_from_start,frame_id,tip_link)` 对应字段；`frame_id` 必须是 URDF 根或显式别名，其他活动关节须有实测反馈。预览不回写状态，不做 IK、碰撞或可执行性认证。

## ROS 适配

| 配置字段（`spatial.ros`） | 消息类型 |
| --- | --- |
| `tf_topic`、`tf_static_topic` | tf2_msgs/TFMessage |
| `robot_pose_topic` | nav_msgs/Odometry，含 parent/child |
| `object_pose_topic`、`grasp_pose_topic` | geometry_msgs/PoseStamped |
| `arm_trajectory_topic` | trajectory_msgs/JointTrajectory |

通用适配按 YAML 显式启用，示例话题不是已有发布者。标准 JointState 已用 URDF 坐标，不再次应用电机 scale/offset；Unitree 输入才按映射转换。
缺反馈或外参时显示等待，不用 URDF 零位冒充实测。地图与雷达不自动融合，`base_link` 不自动等于 `pelvis`。
系统 ROS Python 3.10 可由 `tools/ros2_export.py` 单向输出 JSONL 到查看器环境；高频大点云长期录制使用 rosbag/MCAP。
启动与图层设置见[查看器手册](../README.md)。

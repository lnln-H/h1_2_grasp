# 查看器数据接口

这是展示数据协议，不接受运动命令。每行一个 JSON 对象，必需 `schema_version: 1` 和 `type`。
`elapsed` 为采集端单调时钟相对启动的秒数，允许省略；没有值时使用查看器本地时间。

```json
{"schema_version":1,"type":"body","elapsed":1.0,"q":[0.1],"dq":[0.0],"tau":[0.0]}
{"schema_version":1,"type":"lidar","elapsed":1.0,"points":[[1.0,2.0,0.3]],"frame_id":"livox_frame"}
{"schema_version":1,"type":"hands","elapsed":1.0,"q":[0,0,0,0,0,0,0,0,0,0,0,0]}
{"schema_version":1,"type":"map","elapsed":1.0,"points":[[1.0,2.0,0.0]],"frame_id":"map"}
{"schema_version":1,"type":"path","elapsed":1.0,"points":[[0,0,0],[1,0,0]],"frame_id":"map"}
{"schema_version":1,"type":"control_status","elapsed":1.0,"text":"External control panel not connected"}
```

body 示例仅演示字段；默认模型实际需要 27 个 q/dq/tau，顺序为 YAML `joints` 顺序。
q 是模型弧度，dq 是模型 rad/s；JSONL 上游应已完成电机索引和 scale/offset 转换，显示端不再转换。
tau 是原始估计力矩 Nm；缺失 dq/tau 用 null，不能用虚构零值代替。q 不允许缺失或非有限。
默认手部是右六、左六原始反馈，单位没有推断，不能直接当模型弧度。
map/path 是已转换至 `map` 的 Nx3 数据；原始雷达有独立传感器 frame_id，不自动与地图融合。
未知 schema/type、错误数组形状或坐标系会被拒绝并显示错误。

同进程可直接调用 `renderer.Dashboard.body/cloud/hands` 和 `extensions.DashboardExtensions`。
JSONL 是将相同数据边界跨进程传输的一种简单方式；没有网络监听、服务发现或反向控制通道。
大点云不建议长期使用 JSONL，应由后续二进制/MCAP 数据源实现相同渲染接口。

## 任务与双手相机输入

同进程使用 `Dashboard.task(TaskState(...), elapsed=...)` 和 `Dashboard.camera(side, rgb, depth, elapsed=...)`。
任务类型见 `task.py`，相机要求 RGB 为 H×W×3 uint8，depth 为同尺寸有限正值米制深度。
示例 JSONL 任务事件：

```json
{"schema_version":1,"type":"task","elapsed":9.0,"state":{"stage":"observe","progress":0.4,"distance":0.0,"target_visible":true,"grasp_confirmed":false,"simulated":false}}
```

相机事件字段为 `type: camera`、`side: left/right`、`rgb`（整数像素数组）和 `depth`（米制二维数组）。
阶段名称：`navigate`、`stabilize`、`observe`、`plan`、`grasp`、`lift`、`confirm`；未到确认阶段不能报告抓取确认。
这些事件只改变显示，不会触发运动、调用控制服务或加载 policy。真实 ROS 相机和任务发布者尚未接入。

## 空间数据与 Python API

## 统一约定

- 长度：米；关节角：弧度；轨迹相对时间：秒。
- 所有 Pose 都是 `frame_id` 坐标系中的位置和方向；四元数严格使用 **[x,y,z,w]**。
- 四元数必须接近单位长度（误差不超过 1e-3）；只对舍入误差归一化，拒绝零或明显错误的四元数。
- TF 表示 **parent_from_child**：child 原点及坐标轴在 parent 中的位置/方向。Pose.frame_id 就是 parent。
- 世界坐标系由 `spatial.world_frame` 配置，默认 `map`。
- 机器人根坐标系从实际 URDF 读取，H1-2 为 `h1_2/pelvis`。URDF 原始 link 名（如 `pelvis`）可以直接使用，会映射到带命名空间的帧。
- `base_link` 不自动等于 `pelvis`。只有确认两者同原点、同方向时，才配置显式别名；否则应提供真实固定变换。
- 一个 child 只允许一个 parent。拒绝环路、修改静态 TF、坐标系父节点/权威冲突，以及带 elapsed 的倒序 TF。
- TF 是最新值图，**没有历史插值、时刻匹配、自动超时失效或硬件同步**。外部系统负责时间同步和传感器融合，不能把它当作完整 tf2 Buffer。

## Python API

这些方法调用在已经运行的 `Dashboard` 实例上；模块不依赖控制器。

```python
from h1_2_viewer.spatial_data import Pose, ArmTrajectory

# map -> odom（固定变换示例）
dashboard.tf("odom", Pose("map", [0.2, 0.0, 0.0]), static=True, elapsed=0)

# odom -> URDF root：机器人根节点的位姿。
dashboard.robot_pose(Pose("odom", [1.0, 0.0, 1.0]), elapsed=0.1)

# 手眼外参：示例数字不能用作真机标定。
dashboard.tf("right_camera", Pose("right_wrist_yaw_link", [0.04, 0, 0.03]),
             static=True, elapsed=0.1)

# 相机坐标系中的物体位姿；size 可省略，省略时只画坐标轴和标签。
dashboard.object_pose("cup", Pose("right_camera", [0, 0, 0.5]),
                      size=[0.07, 0.07, 0.12], elapsed=0.2)

# 抓取目标是末端的目标位姿，不是运动指令。
dashboard.grasp_pose("right", Pose("pelvis", [0.4, -0.2, 0.1]), elapsed=0.2)
```

以上例子的位置、方向、时间和尺寸仅说明格式。需要先接入真实 body 反馈，才能沿活动关节链将相机观测变换到身体/地图。
**URDF 的零位参考图形不会冒充实测 TF**：缺少关节反馈或外参时，物体数据会保留并显示等待，补齐后自动重投影。
传入 `map` 的物体即使没有关节反馈，仍可在地图视图中显示；身体视图需要定位链连接。

轨迹输入为命名关节的计划位置序列，不按数组索引猜关节：

```python
# joint_names：此次计划涉及的 URDF 关节名，positions：N×M。
# time_from_start：N 个递增时间，至少两个采样点。
trajectory = ArmTrajectory(
    trajectory_id="right_approach",
    joint_names=joint_names,
    positions=planned_joint_positions,
    time_from_start=planned_times,
    frame_id="pelvis",
    tip_link="right_wrist_yaw_link",
)
dashboard.arm_trajectory(trajectory, elapsed=1.0)
```

FK 预览用计划关节值加接收时的实测其他关节值。末端链上未包含在计划中的活动关节必须已有实测值，否则拒绝预览。
frame_id 必须是 URDF 根节点（或其显式别名），因为 FK 输出相对该根节点；不能把它随意标成 map 或 camera。
预览端点是 `tip_link`，不是默认假设的夹持中心；需要 TCP 时请在 URDF 中加入相应固定工具 link。
显示轨迹与末端路径不会向实际关节状态回写。时间数组用于标注计划时长，**不会在未来时间点自动执行或播放电机目标**。
不做碰撞检测、IK、动力学可行性或关节限位安全认证。

## JSONL v1

与现有 body/camera/task 共用单向 JSONL 输入。每行一个对象；`elapsed` 是共同起点的非负秒数。

```json
{"schema_version":1,"type":"tf","elapsed":0,"child_frame":"odom","static":true,"pose":{"frame_id":"map","position":[0.2,0,0],"quaternion_xyzw":[0,0,0,1]}}
{"schema_version":1,"type":"robot_pose","elapsed":0.1,"pose":{"frame_id":"odom","position":[1,0,1],"quaternion_xyzw":[0,0,0,1]}}
{"schema_version":1,"type":"object_pose","elapsed":0.2,"object_id":"cup","size":[0.07,0.07,0.12],"pose":{"frame_id":"map","position":[1.4,-0.2,1.1],"quaternion_xyzw":[0,0,0,1]}}
{"schema_version":1,"type":"grasp_pose","elapsed":0.2,"grasp_id":"right","pose":{"frame_id":"pelvis","position":[0.4,-0.2,0.1],"quaternion_xyzw":[0,0,0,1]}}
```

`arm_trajectory` 事件包含一个 `trajectory` 对象，字段与上述 `ArmTrajectory` 同名：
`trajectory_id`、`joint_names`、`positions`、`time_from_start`、`frame_id`、`tip_link`。
JSONL 图片/大数组适合联调，不建议用它长期传输高频大数据。

## 可选 ROS 适配

默认全部关闭，避免假定机器人真实话题。确认话题后，在自己的 YAML 中开启需要的项：

```yaml
spatial:
  world_frame: map
  frame_aliases: {}  # 例如 base_link: pelvis，必须先确认原点/方向确实一致
  ros:
    tf_topic: /tf
    tf_static_topic: /tf_static
    robot_pose_topic: /odom
    object_pose_topic: /perception/target_pose
    grasp_pose_topic: /planning/grasp_pose
    arm_trajectory_topic: /planning/arm_trajectory
    object_id: target
    grasp_id: right
    trajectory_id: right_arm_plan
    tip_link: right_wrist_yaw_link
```

这里的话题名称只是**配置示例**，不是本仓库已经存在的发布者。

| 配置 | ROS 类型 | 含义 |
|---|---|---|
| tf_topic | tf2_msgs/msg/TFMessage | 动态坐标变换，按 child 缓存，不会仅保留整批 TF 的最后一条 |
| tf_static_topic | tf2_msgs/msg/TFMessage | 静态外参，使用可靠、transient-local QoS |
| robot_pose_topic | nav_msgs/msg/Odometry | header.frame_id 是 parent，child_frame_id 必填；只读取 pose，不读 twist |
| object_pose_topic | geometry_msgs/msg/PoseStamped | 单个配置 object_id 的位姿 |
| grasp_pose_topic | geometry_msgs/msg/PoseStamped | 单个配置 grasp_id 的目标位姿 |
| arm_trajectory_topic | trajectory_msgs/msg/JointTrajectory | 读取 joint_names、positions 和 time_from_start |

JointTrajectory.header.frame_id 为空时明确使用 URDF 根节点；非空时必须与根节点/别名一致。
普通 arm 轨迹没有腰部等状态时，需先有 body 反馈，才能正确计算 FK。
内部 URDF link 的 TF 由关节反馈拥有；ROS 适配器跳过这些内部 link 的重复 TF，接入定位和额外传感器变换。
显式 Python/JSONL 尝试覆盖内部 URDF TF 会报错，避免两套来源争夺身体姿态。

相机位姿不能同时作为“map 下的自由节点”又作为“手腕下固定节点”重复挂父节点。定位系统应输出合适的根节点位姿，或在外部先完成转换。
订阅本身不发布任何控制命令。所有新 ROS 配置也适用于 Python 3.10 采集端 `tools/ros2_export.py` → JSONL → Rerun 的隔离链路。
当前 ROS 输入使用接收/处理时刻；未把不同硬件时钟强行当成已同步时间戳。

## 验证与当前限制

模拟 demo 通过同一组接口发送：带旋转的 map→odom、移动的机器人根位姿、手腕→相机外参、物体位姿、抓取目标和命名关节轨迹。
机器人在地图中用位姿坐标轴标记；左上保留局部机器人视图。原始雷达仍独立显示，没有宣称实现定位、点云融合或 SLAM。
ROS 适配器已实现并以模拟消息验证；没有启动 ROS 节点或连接真机验证。

真实接入时再提供：实际 topic/type、frame 树及根节点定义、手眼标定、末端/TCP 定义、关节命名，以及各数据源时间基准。当前搭建和模拟验证无需这些真机资料。

## 控制目标事件

`body_target` / `hand_target` 使用 `schema_version: 1`、`type`、`q`、可选 `elapsed`。
身体 q 按配置关节顺序排列；手部 q 为右六左六的 [0,1] 值，只更新目标曲线。
启动旁路订阅见 [查看器手册](../README.md#控制目标旁路观察)。

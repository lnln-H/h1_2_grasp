# 真机抓取调参

真机抓取统一修改 [realworld/grasp/tuning.yaml](../realworld/grasp/tuning.yaml)，只由真机加载；修改不会影响仿真。各参数旁已写单位、坐标系和作用，修改后重启真机抓取程序。仿真位置补偿全部为零，直接按保存抓姿计算目标；两端继续使用同一任务与IK算法。

## 坐标与单位

| 名称 | 定义 |
| --- | --- |
| 纸盒局部 O 系 | 原点为纸盒中心，X/Y/Z 分别沿 85/140/105 mm 边；XY 面是 85×140 mm 面，法线为 ±Z；YZ 面法线为 ±X |
| W 任务场景系 | 真机 task_ground；+Z 沿重力反方向。不是纸盒系，也不是骨盆系 |
| pelvis 骨盆系 | X 向前、Y 向左、Z 向上；真实视觉工作区使用此坐标系 |
| 关节角 | rad；配置中后缀为 `_deg` 的参数用度，`_deg_s` 用度/秒 |
| 真机 Inspire 速度 | 归一化 0～1/s，不是 rad/s；准备/闭合手型仍填 rad，由适配器转换 |

纸盒长宽高属于物体资产定义，在 `assets/objects/paperbox.yaml` 修改；相机手眼标定、网络和话题属于 `realworld/grasp/config.yaml`，不通过抓取偏移代替标定。

## 常用调参位置

以下路径均指真机 `tuning.yaml` 内的路径。

| 要调什么 | 参数 | 当前值与作用 |
| --- | --- | --- |
| 预抓取向外退 | `task.above_object_x_retreat_m` | 0.05 m，沿纸盒 ±X 远离中心，取当前所在一侧 |
| 最后再靠近纸盒 | `task.grasp_face_approach_m` | 0.02 m，沿纸盒 XY 面法线朝中心；平放下降，立放随面转为侧向接近；预抓取点不移动 |
| 最终抓取位沿 X 调整 | `task.grasp_object_x_retreat_m` | 0.02 m，沿纸盒 ±X 朝骨盆一侧，作用于最终抓取目标 |
| 预抓取抬高 | `task.safe_transit_clearance` | 0.08 m，W 系 +Z |
| 分别微调两种抓姿 | `task.grasp_poses[].world_position_offset_m` | W 系 XYZ，当前均为 `[0,0,-0.035]` m；立放时仍沿世界轴，不是纸盒法线 |
| 共用额外高度 | `task.grasp_height_offset_m` | 0 m，W 系 +Z，叠加于模板目标 |
| 指定或禁用模板 | `task.grasp_pose` / `task.grasp_poses[].enabled` | null 自动选；单路径则强制使用指定模板 |
| 抓姿优先级 | `selection_bias`、`pose_selection_*_weight` | 越低越优先；评分不能替代 IK 的有效关节结果 |
| 观察位 | `task.vision_observation_arm` | 实测7关节，rad；右臂初始参考自动引用此映射 |
| 恢复胸前准备位 | `task.vision_return_arm` | 改为 `${grasp_tuning.chest_ready_arm}`；当前 null，不经过胸前位；历史捕获值保留 |
| 准备/闭合手型 | `task.grasp_hand_open_targets_rad` / `grasp_hand_closed_targets_rad` | 默认 `{}`；填需覆盖的活动关节及绝对角度，未填关节沿用现有模板逻辑 |
| 闭手快慢 | `task.close_seconds` | 3 s；实际真机运动还受 `real_grasp_tuning.max_hand_speed` 限制 |
| 预抓取保持/下降闭手等待 | `task.above_object_seconds` / `descent_close_timeout` | 3 s / 5 s；下降误差 ≤1 cm 可提前闭手 |
| 试提和抬升 | `test_lift_height` / `lift_height` | 0.03 / 0.10 m，沿 W 系 +Z；试提从闭手结束的实测手腕位起算，正式抬升目标相对最终抓取位 |
| 运动等待与反馈门槛 | `task.motion_timeout`、`position_tolerance`、`orientation_tolerance_deg` 等 | 时间 s、距离 m、角度 deg；位置标准引用预抓取 IK 的同一个 3 cm 值 |
| IK 和插补 | `controller.ik.*` | 端点 2 cm/15°，预抓取 3 cm/20°，试提2 mm；姿态 IK 容差填 rad |
| 真机关节/手部速度 | `real_grasp_tuning.max_arm_speed` / `max_hand_speed` | 0.45 rad/s / 0.25归一化单位/s |
| 真机接受的视觉工作区 | `real_grasp_tuning.object_workspace` | pelvis系 XYZ，m；不改变识别出的位姿 |

## 真机加载规则与仿真隔离

本文件的 `task`、`controller` 覆盖基础 profile，仅用于真机；`real_grasp_tuning` 为真机接口字段，其中腰部/反馈/几何等开关引用上方值，避免改两处。当前真机允许腰 yaw 参与 IK（`controller.ik.allow_waist=true`）、`attempt_only`、关闭实测到位等待和几何检查；其余微调值保持不变。

真机流程：`realworld/grasp/config.yaml` 指定 `grasp_program` 和 `tuning_file: tuning.yaml` → 加载基础 profile → 叠加真机微调 → 应用到同一 GraspTask。硬件配置中不应重复写调参键，重复会明确报错。`tuning_file` 相对硬件配置文件所在目录解析，也支持绝对路径。

真机 `--ik-method` 优先于文件中的方法；若希望完全由文件决定，启动时省略该参数。修改本文件的 `controller.ik.solve_approach_position_tolerance` 会同步改变真机 `task.position_tolerance`，不改变仿真容差。

仿真仅通过原有 `load_config` 加载 `config/paperbox_upper_body_foundationpose.yaml` 等文件，不读取真机 overlay。配置隔离不复制任务或IK代码。

`config/shared/real_observation_pose.yaml`、`grasp_ready_pose.yaml` 继续作为仿真的参考姿态；真机观察位与保存的胸前位独立在 `tuning.yaml` 中。真机胸前位当前仍停用。

## 手型覆盖示例

只更改闭合时的食指和中指，其他关节仍读取抓姿模板：

```yaml
task:
  grasp_hand_closed_targets_rad:
    right_index_1_joint: 1.20
    right_middle_1_joint: 1.20
```

这里只展示需编辑的片段，不要在同一 YAML 内另建第二个 `task:`。可用关节名和默认行为写在真机配置的手型段；角度须在机器人模型关节范围内。准备手型覆盖用于真机 IK 预检，闭合终点覆盖用于真机闭手插值。`grip_preload_*`、接触力及保持参数主要作用于 `contact_and_lift`；真机 `attempt_only` 不据此报告抓牢。

[仿真运行](simulation.md) · [真机运行](../realworld/README.md)

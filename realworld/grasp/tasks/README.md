# 抓取任务：配置、示教数据与调参

PC3 的 `H1_CONTROL_MODE` 只有 `stand`、`teach`、`grasp`。`teach` 和 `grasp` 使用同一个 `H1_TASK_DIR`，也可传 launch 参数 `task_dir:=绝对路径`。当前支持 `task_type: grasp`，其他任务类型不能作为抓取执行；不同物体通过任务目录区分。

银块默认 `grasp_side: left`，改为 `right` 可恢复右手抓取。未指定时默认右手。示教与抓取都按 `grasp_side` 选择手臂。左手有完整的本侧示教对时直接使用，否则仍镜像旧版右手示教对。银块视觉物体中心的 pelvis 坐标 Y 接收范围为 -0.65 至 0.65 m；现场仍须核对手臂可达性和路径。

## 目录与加载顺序

```text
<任务>/
  task.yaml             # 任务类型、物体 ID、资产、标定、基础配置
  tuning.yaml           # 真机调参与控制配置
  tuning_taught.yaml    # 旧版覆盖，保留原文件
  tuning_taught_left.yaml   # 新左手覆盖
  tuning_taught_right.yaml  # 新右手覆盖
  taught/               # 观察、捕获、姿态对和历史覆盖
```

`task.yaml` 指定 `grasp_program`、`object_id`、`object_asset` 和 `tuning_file`；程序加载基础 profile，再叠加 `tuning.yaml`、同目录 `tuning_taught.yaml` 和所选侧的覆盖。新姿态对在原 `taught/` 下按 `pair_left_*.json`、`pair_right_*.json` 区分。示教覆盖可能改变抓姿、偏移和手型，因此检查活动配置不能只看基础调参。修改后须重启进程。仿真不加载真机覆盖，共同任务和 IK 不复制。

任务目录人工框选路径首次画框后由 PC5 协调器在后续观察恢复首帧分割参考并重新注册；识别进程重启后须重新画框；旧 `foundationpose_observe_mode` 在该路径不生效。详情见[视觉链路](../PERCEPTION.md)。

已有任务为 [纸盒](paperbox)、独立示教用的 [头部相机纸盒](paper_box_head) 和 [银块](silver_block)。头部纸盒沿用纸盒的物体 ID 和资产，示教数据独立保存。银块与头部纸盒使用相同的选姿、IK、增益和动作时序，均要求 `rotation_only` 搭配 `foot_cartesian`。银块保留自己的模型、示教姿态和手型。银块示教和抓取默认使用头部相机，PC5 识别也默认使用头部相机。控制端的 `H1_OBSERVATION_CAMERA` 优先于任务的 `observation_camera`，两者都未设置时使用右腕。示教在同一轮观察中保存预抓取和抓取后，生成姿态对并原子更新覆盖；只保存一个不会激活不完整姿态对。抓取启动要求覆盖及其姿态文件存在、资产一致。首次示教可以没有覆盖，但保存时需要已有模板或六个显式闭手关节目标。详见[示教](../TEACHING.md)。旧数据不要删除。

## 常用调参

以下是参数含义，实际值以所选任务及其覆盖为准：

| 参数 | 含义 |
| --- | --- |
| `task.grasp_pose`、`task.grasp_poses` | 单个抓姿或候选列表；示教覆盖可指定生成的姿态对 |
| `task.grasp_selection_mode` | `ik_preflight` 原候选预检；`rotation_only` 不预解候选/预抓取 IK，按完整旋转角选择，要求 `foot_cartesian` |
| `task.above_object_x_retreat_m`、`task.grasp_object_x_retreat_m` | 预抓取和抓取目标沿物体局部 X 的位置调整 |
| `task.grasp_face_approach_m`、`task.grasp_height_offset_m`、`task.safe_transit_clearance` | 法线方向、任务系高度和安全移动相关的目标偏移 |
| `task.grasp_hand_open_targets_rad`、`task.grasp_hand_closed_targets_rad` | 活动手指关节的准备/闭合角度覆盖，rad；须符合模型关节范围 |
| `task.vision_observation_arm` | 观察位右臂关节角，rad |
| `task.pregrasp_dwell_seconds`、`task.descent_close_position_tolerance`、`task.descent_close_timeout`、`task.close_seconds` | 预抓取保持、下降闭手阈值/超时、闭手时间 |
| `task.test_lift_height`、`task.lift_height`、`task.test_lift_seconds`、`task.lift_seconds` | 试提/抬升高度及动作时间 |
| `controller.ik.*` | IK 后端、容差、插补和腰部参与等；显式 `--ik-method` 优先 |
| `real_grasp_tuning.max_arm_speed`、`max_hand_speed` | 腰臂发送限速（rad/s）；`max_hand_speed` 不再限制手部发送，仍用于保留原有张手等待时间的计算 |
| `real_grasp_tuning.object_workspace` | pelvis 系的视觉物体中心接收范围，m |

物体系原点为物体中心，X/Y/Z 对应资产配置的轴；任务系 `task_ground` 的 Z 沿重力反方向，原点以初始右脚支撑面为参考。视觉工作区使用 pelvis 系，姿态四元数为 wxyz。手眼标定属于任务平台配置，不能靠抓取偏移代替。

当前任务为 `attempt_only`，关闭运动和手指实测到位及模型几何检查，允许有限且限位内的未收敛 IK 解；目标到位和抓取结果须现场确认。接口检查、身体反馈新鲜度、目标有限值/关节限位和发送限速仍在。修改设置前阅读[运控](../CONTROL.md)和[共同任务](../../../src/h1_2_wbc/tasks/grasp/README.md)。

真机手部发送阶段目标时不生成中间插值：闭手直接发送闭手终点，示教时也直接发送张手目标；手部有限值及归一化范围检查仍在。原有闭手、张手和拇指等待时间保留，等待结束后须现场确认手部位置。Inspire 驱动内部的运动速度需由其自身确认；仿真闭手默认仍使用插值。

## 物体注册与保存

`object_id` 须与 PC5 `realworld/deployment/config/pc5_tracker.yaml` 的 ID 一致；`object_asset` 是共同模型资产，两者可以不同。PC5 从本机项目根目录解析清单内的 mesh 路径，当前 tracker 启动时加载清单中的所有 mesh，文件都必须存在。增加物体需在 PC5 放置 mesh、登记 ID 并重启识别进程，同时配置 PC3 的共同资产与任务目录。框选和请求关联见[视觉链路](../PERCEPTION.md)。

示教先人工确认识别结果并调用 `run.sh --pose-debug --save-object`，再调用 `--save-pregrasp` / `--save-grasp`；请求发送给已运行的示教进程，目录由该进程决定。启动、停控及完整命令见[日常启停](../../deployment/DAILY_STARTUP_TMUX.md)。

银块任务的收尾返回关节目标设为观察位：结束请求仍先张手、返回观察位，再执行最终返回目标；左手任务将默认右臂目标映射到左臂，并按配置归位腰部。预抓取示教位置按示教时物块中心指向预抓取点的水平径向外移 10 cm，偏移随物体姿态旋转。实测到位检查已关闭；命令完成后须现场确认实际位置。

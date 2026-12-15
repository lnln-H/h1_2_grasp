# 物体注册、框选与位姿链路

## 可选头部相机

默认仍为右腕。头部模式需要 PC5 识别 `camera:=head`、PC3 环境变量 `H1_OBSERVATION_CAMERA=head`，Laptop 框选窗口收到 PC5 协调状态后自动切换到头部图像，启动命令见[日常启停](../deployment/DAILY_STARTUP_TMUX.md)。PC5 协调器拒绝相机话题不匹配的框选；PC5 若仍使用右腕图像，位姿的 frame 检查会拒绝它。切换时先停止旧识别和运控进程，再重启并重新框选，不并行启动两个 tracker。

PC3 默认使用模型中的头部安装位姿：`torso_link → camera_link` 平移 `[0.11109, 0.01750, 0.68789]` 米、RPY `[0, 0.8859291283123216, 0]` 弧度；假定彩色光学原点与 `camera_link` 重合，再应用 ROS 光学轴转换（光学 X 向右、Y 向下、Z 向前）。这是名义外参，不是实测标定，也没有计入驱动可能发布的相机内部平移。若以后有实测值，可选用 `H1_HEAD_CAMERA_CALIBRATION` 指向 YAML 覆盖整个 **torso_link 到 head_color_optical_frame** 变换：translation 为光学原点在 torso_link 中的位置（米），quaternion_wxyz 为其相对 torso_link 的旋转，顺序 w,x,y,z。

```yaml
reference_body: torso_link
camera_frame: head_color_optical_frame
translation: [x, y, z]
quaternion_wxyz: [w, x, y, z]
```

确保实际图像和位姿消息的 frame_id 确实为 `head_color_optical_frame`；不同驱动配置需先调整使其一致。头部模式仍执行所选任务配置的右臂观察位动作，需确认头部视野无遮挡且该动作适合现场；它不会通过移动右臂调整头部朝向。示教和抓取使用同一任务目录，切换相机后应验证物体位姿及示教结果。名义外参的误差会直接影响抓取目标，离线检查不能验证现场精度。

PC5 的 `pc5_foundationpose.launch.py` 启动 `pose_tracker` 的 SAM2 分割节点、FoundationPose 位姿节点和服务；Laptop 的 `manual_box_window.py` 只接收相机图像、显示窗口和发送框选，不加载 mesh、不计算分割。PC5 相机驱动单独启动。日常操作见 [启动文档](../deployment/DAILY_STARTUP_TMUX.md)。

FoundationPose 初始注册及搜索注册共使用 128 个旋转候选，线程式注册默认每批细化 128 个候选，评分输入渲染批次也为 128；Scorer 仍一起评分全部候选。离线合成 refiner 测试见 [基准说明](../deployment/benchmarks/README.md)，该结果不包含在线调度、Scorer 或 SAM2 并发，较大批次可能增加逐帧跟踪等待；实际延迟和内存需在现场识别流程中验证。

## 一次任务观察

1. PC3 进入观察并准备就绪后，发送任务物体 ID、相机话题和请求代次；不订阅或转发框选坐标。
2. PC5 的 `fp_box_coordinator` 按 ID 向本机 FoundationPose 注册 mesh，并在 Laptop 窗口显示请求状态。Laptop 框选后将坐标直接发给 PC5，PC5 校验当前代次、相机、图像尺寸和框的有效性，调用本机 SAM2 提示服务。
3. PC5 按物体 ID 和相机将成功的像素框保存在 `~/.h1_grasp_boxes/`。下一轮观察或识别进程重启后，会在同尺寸的新鲜图像上尝试复用；操作员的新框成功后覆盖旧框。复用的是像素坐标，不是物体追踪：相机或物体移动、遮挡或图像变化后，旧框可能选中错误目标，必须检查可视化并在需要时重新框选。框选期间物体和相机应保持静止。
4. PC5 确认分割后发布当前代次状态；PC3 只接收该代次确认之后的图像位姿，并保留 ID、坐标系、请求/提示时间、trust、跟踪状态、工作空间、取消代次等检查。旧异步调用完成前不会提交新代次；PC5 状态超时、识别失败或手动替换框时，PC3 不再使用旧提示的位姿。当前人工框选路径尚未按 `vision_max_age_sec` 拒绝超龄图像，也未按 `sync_tolerance` 拒绝关节时间差过大的匹配。

新协调流程每轮注册并在当前图像重新提示，不使用旧 `foundationpose_observe_mode` 的 `restart` / `continuous` 区分。PC3、PC5 和 Laptop 需同时部署匹配版本，PC5 识别 launch 启动协调器。兼容路径 `auto_prompt_ros.py` 不受影响。

## 配置和排错

- PC3 `object_id` 必须与 PC5 清单的 ID 完全一致；`object_asset` 是共同模型身份，两者可以不同，如纸盒目前分别是 `block` 和 `paperbox`。
- mesh 路径由 PC5 的 `H1_SCENE_ROOT` 相对解析。新增物体须同步 mesh 到 PC5、维护本机清单并重启识别进程；Laptop 不承担注册。
- PC3、PC5、Laptop 的 ROS domain、CycloneDDS 网卡和时钟须匹配。图像时刻对应的身体反馈是手眼变换输入；对时和网络不正确会导致帧被拒绝。
- 窗口一直等待时，查看 PC3 当前任务及注册错误、PC5 服务/mesh 日志、ROS domain 和窗口请求状态；识别重启后应重新发起观察。框选成功不保证位姿可信或任务可达。
- PC3 的 `[vision-wait]` 日志列出当前等待原因、框选状态、最后一帧的物体 ID/追踪状态、图像年龄、最近关节时间差，以及任务快照是否接受该帧；`[grasp-wait]` 表示任务线程尚未返回。时间指标目前仅供诊断，不代表上述缺失的阈值检查已经开启。
- 旧的独立 `--config` 入口仍可能使用 `auto_prompt_ros.py`；任务目录日常路径使用 `remote_prompt.py` 和 PC5 的 `fp_box_coordinator.py`，两者不可混为一谈。

SAM2 召回逻辑在 `pose_tracker_ros2` 中对每个物体固定读取最近一次成功的前景示教帧，其余读取预算用于其他视角及必要的负例；这不保证识别结果正确。该逻辑须部署到 PC5 并重启识别进程后才生效，示教帧仍是进程内存，重启后不会自动恢复。

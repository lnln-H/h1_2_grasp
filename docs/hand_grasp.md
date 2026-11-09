# Inspire FTP Hand 抓姿调试

只使用官方 H1-2 URDF 中的 Inspire FTP Hand。左右手、独立工具和整机共用
`assets/h1_2/left_hand.xml` 与 `right_hand.xml`。

## 启动与交互

```bash
uv sync --python 3.12 --extra newton
uv run python scripts/hand_grasp_editor.py
uv run python scripts/hand_grasp_editor.py hand=left
```

编辑器使用 Newton ViewerGL，在 macOS、Linux 和 Windows 均使用普通 Python。
暂停时左键拖动手掌平移，Shift+左键旋转；拖动指节用耦合点 IK。
中键拖动旋转相机，Shift+中键平移，滚轮缩放；左侧面板的 Example Options 中提供
手掌位姿、六个主动关节滑块以及保存、加载和张闭手按钮，并显示手根相对物块的位置与 wxyz 四元数。空格或 Pause 控制仿真。

在 ViewerGL 的 **Visualization → Show Contacts** 打开接触显示，也可在启动时设置
`show_contacts=true`。黄色点表示 MuJoCo 接触位置，绿色箭头表示法向，红色箭头
表示作用在第一个碰撞几何上的接触力；无有效约束力时没有红色箭头。`Contact Mode`
只控制黄色点，不对粘着或滑动分类。暂停调姿时显示当前前向计算的接触，运行时
显示物理模拟的接触。

## 主动关节与 mimic

每手 12 个物理关节、6 个主动通道，前缀为 `left_` 或 `right_`：

| 主动关节 | 范围 rad | 作用 |
| --- | --- | --- |
| `thumb_1_joint` | 0–1.1641 | 拇指旋转 |
| `thumb_2_joint` | 0–0.5864 | 拇指屈曲 |
| `index_1_joint`、`middle_1_joint`、`ring_1_joint`、`little_1_joint` | 0–1.4381 | 四指屈曲 |

四指第二关节为第一关节的 1.0843 倍；拇指第三关节为第二关节的 0.8024 倍，
第四关节为第三关节的 0.9487 倍。原始从动限位完整保留。物理用 native equality；
暂停时显式同步从动角，拖动 IK 的雅可比包含传动链。

## 物理抓取与暂停恢复

编辑场景包含独立动态手、地面和 **7.5×16×7 cm、0.1 kg** 物块，与整机抓取共用 [grasp_object.xml](../src/h1_2_wbc/assets/scenes/grasp_object.xml) 的几何、质量和颜色。手根是官方
`left_base_link` / `right_base_link` 的局部原点；动态腕部通过 weld 跟踪 mocap。
运行时只移动目标，不直接改写动态手和物块位姿。
重力为 `[0,0,-9.81]`，手和物块均不使用重力补偿；腕部由 weld 支撑和带动。

空格记录当前状态，屈曲主动目标向内增加 0.1 rad 并裁剪到限位，拇指
`thumb_1_joint` 目标保持不变。屈曲目标在 1.5 秒内线性闭合，两秒 smoothstep 上移 10 cm，再保持一秒。
独立手与整机的手部 PD 增益共用 `controller/pd.yaml` 的 `controller.hand` 配置，默认 Kp=10、Kd=0.2；
独立手模型的电机受官方 **±10 N·m** 限幅，整机右手使用配置的 ±15 N·m。
目标更新 50 Hz，PD 力矩每个 500 Hz 物理子步重新计算；ViewerGL 目标显示频率为 50 Hz。

成功要求最终持续至少 0.5 秒满足：物块抬升 5 cm、相对跟随误差小于 3 cm、
有手部承载接触且没有地面支撑。再次暂停恢复准备好的手、关节和物块，速度及时间
归零；重复运行不累加闭合量。

## 姿态文件

默认 `grasp_poses/ftp_right.json` / `ftp_left.json`；S 保存、L 加载、R 重置。
运行前及关闭窗口时自动保存；运行中保存准备好的姿态，不保存抬升瞬间。
仓库只附带调试通过的右手抓姿 `grasp_poses/ftp_right_migrated.json`（对应 7.5×16×7 cm 物块）；
默认文件不存在或与当前物块尺寸不符时会自动加载它。整机抓取优先使用与当前物块匹配的姿态，
因此旧尺寸的遗留文件不会在无提示的情况下决定抓取。自己实验产生的姿态可用
`*.local.json` 命名以免被提交。

```bash
uv run python scripts/hand_grasp_editor.py pose=grasp_poses/my_ftp.json
uv run python scripts/hand_grasp_editor.py headless=true grasp_test=true load=grasp_poses/my_ftp.json pose=/tmp/replay.json
```

v3 格式以 `hand_in_block` 保存手根在物块坐标系中的位置和 wxyz 四元数，并以
`wrist_in_object` 保存掌部力传感器（整机 `grasp_site`）相对于物块的位姿。保存时还
根据当前主动关节角和 `task.close_delta`（默认 0.1 rad）生成 `finger_targets.open/closed`；
拇指 yaw 保持不变。从编辑器读取时，以保存的相对变换和 `block_world` 恢复世界姿态；
`hand_world` 是方便检查的快照，不是相对姿态的计算依据。

旧普通 Inspire 的 v1/v2 和 `R_/L_` 抓姿不能直接作为 FTP 抓姿。旧 10×5×5 cm
物块的 FTP v3 姿态会自动迁移：保留手相对于物块的位姿和关节角，调整物块高度以保持
原来的离地间隙。为保护原文件，后续保存会使用同目录下新的 `_migrated.json` 文件名；
如果该名称已存在，会自动选择不冲突的名称。下次使用默认路径启动时，如果已有迁移后的姿态，
会优先加载最近保存的版本。物块尺寸变化后接触关系可能改变，请重新检查并调姿。

## 在整机任务中使用

整机默认读取 `task.grasp_poses` 中记录的普通抓姿和立腕抓姿；如果候选列表为空，才读取
右手编辑器的默认保存文件或最近保存的兼容迁移文件。也可以通过 `task.grasp_pose`
显式指定一个文件，此时不会自动选择其他姿态：

```bash
uv run python scripts/hand_grasp_editor.py pose=grasp_poses/my_ftp.json
uv run python -m experiments.newton_grasp task.grasp_pose="$(pwd)/grasp_poses/my_ftp.json" run.seed=2
```

编辑器按 S 或退出窗口时保存。整机任务使用当前物块的位置和朝向，把保存的物块坐标系
下的腕部位姿转换到世界坐标，公式为 `p_world = p_object + R_object @ p_relative`，
`q_world = q_object ⊗ q_relative`；因此相同相对抓姿可以用于不同的物块位置和朝向。
通过 `task.symmetry_angle_deg` 选择物块局部 Z 轴 0° 或 180° 抓姿，默认 180°；
角度和文件写入运行结果。物块绕竖直轴本身还有 180° 对称，每个保存姿态都会产生两个候选。
整机任务把所有候选换算成世界腕姿后统一评分：以相对机器人实际初始腕姿的完整旋转差为主；
`task.initial_rotation=null` 时从 `controller.initial_arm` 前向计算该参考姿态，再由
初始腕部到目标腕部的移动距离仍会记录，但默认权重为 0，不参与选择；程序按完整末端旋转差、
IK 终点误差和姿态优先级选择总分最低的候选。最终文件、对称角、旋转误差和移动距离
会打印到日志并写入运行结果。每项候选的 `max_initial_rotation_error_deg` 限制相对初始姿态的
完整手腕转角；普通姿态默认 75°，立腕姿态默认 90°，避免选择需要反向翻腕 150° 以上的分支。只比较手腕 z 轴
不可行——两个候选的点积仅差约 0.03。评分使用重置完成后的初始腕姿，不使用运动过程中的实时腕姿。
拇指相对四指的世界坐标 Y 只记录为诊断信息，不作为硬约束。候选选择对全部方向统一检查
完整手腕转角、IK 可达性和拇指路径安全性，再对剩余方向评分，避免较近但实际不可执行的方向胜出。
同时，接近和下降阶段会伸直四指，并把拇指 yaw 固定到候选的 `approach_thumb_yaw`，再对进入最终
接触区前的关节插值路径采样；拇指—物块发生提前穿入的候选会被拒绝。腕部到达抓姿后保持
该候选配置的拇指 yaw，只让屈曲关节向保存的闭合目标插值，避免拇指横扫推动物块。运行结果用
`grasp_pose_thumb_path_clearance_m` 记录路径余量。
仿真真值随机模式还会在正式重置前用同一套规则检查位置和 yaw；若四个候选均不可靠，就在
完整配置区域中重新采样，最多尝试 `task.object_sample_max_attempts` 次。
任务侧通过 MuJoCo 运动学求解右臂目标。零空间损失除了手肘—躯干间距和右肩 roll 偏好，
还直接优化手肘相对肩—手连线的外展偏移；正值表示手肘朝机器人右外侧，负值表示手肘向内。
一次性求解会对终点和整段关节插值采样施加 `min_elbow_outward_offset` 硬约束，增量模式也会
逐步回退不满足下限的关节目标。期望外展量、两种求解方式的损失权重和硬下限都可在
`controller/pd.yaml` 中调整。运行结果中的 `final_elbow_outward_offset_m` 与
`minimum_elbow_outward_offset_m` 分别记录最终值和实际控制轨迹的最小值。该采样约束不等同于
连续碰撞检测。使用当前编辑器抓姿可以完成抓取；区域边缘的物块位置仍可能因
腕部朝向收敛不到 `task.orientation_tolerance_deg` 而停滞并超时失败。
静态可达并不保证运动轨迹无碰撞或抓取成功。当前
整机任务只控制右手；左手 v3 文件不能用于此入口。接近和下降时，整机将各屈曲关节
伸展至关节下限，并把拇指 yaw 固定到候选配置；到位后只让屈曲关节线性运动至文件中的
`finger_targets.closed`，保持阶段再施加小幅预紧。
编辑器保存闭合目标时在调整的手型上增加 `task.close_delta`。
能读取姿态不保证物理抓取成功，仍需用仿真检查。
当前立腕文件 `grasp_poses/ftp_right_upright.json` 已记录调好的准备姿态。独立手文件中的
`grasp_test` 为空；整机固定该姿态、随机种子 2 的验证已成功抬升约 8.9 cm，仍应通过批量
随机物块实验继续统计成功率。

已有同尺寸但缺少 `wrist_in_object` 或 `finger_targets` 的旧 v3 文件，可以先在更新后的
编辑器中加载、重新保存；历史整机相对抓姿格式仍可读取。

启动选项、频率和控制参数使用 [Hydra 配置](../config/README.md)，可以通过
`--cfg job --resolve` 查看。编辑器的物理模拟使用原生 MuJoCo，显示使用 Newton
ViewerGL；整机 grasp/switch 使用 Newton 的 MuJoCo CPU 后端和相同的 ViewerGL。

# H1_2：MuJoCo 逆运动学 + Newton 动力学仿真

本项目按照“环境类、控制器类、实验入口”拆成三个 Python 文件：

| 文件 | 职责 |
|---|---|
| `grasp_env.py` | 在 Newton 中创建 H1_2、桌子、长方体、地面和 MuJoCo 动力学求解器 |
| `robot_controller.py` | 用 MuJoCo 求右臂 IK；用 Newton 的低刚度 PD、重力补偿和力矩限幅跟踪关节目标 |
| `experiment.py` | 导入前两个模块，生成随机目标、运行仿真、显示误差并写出 CSV |

这里的流程严格是：

```text
随机末端目标
    ↓
MuJoCo 模型 + 雅可比阻尼最小二乘 IK
    ↓  右臂 7 个关节角
Newton 环境 + PD/重力补偿控制
    ↓
Newton MuJoCo 动力学求解器推进仿真
    ↓
测量右手 TCP 误差并保存 CSV
```

也就是说，逆运动学不是用 Newton 的 `IKSolver` 求的。`MuJoCoRightArmIK` 独立载入 H1_2 的 MJCF，调用 `mujoco.mj_forward` 和 `mujoco.mj_jac` 做 IK；求出的七个右臂关节角再交给 Newton 控制器和 Newton 场景。

## 1. 安装

建议使用 Linux 和 Python 3.11/3.12：

```bash
cd newton_h1_2_scene
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

`newton[examples]` 会安装 Newton、Warp、MuJoCo 及可视化依赖。

## 2. 运行

有图形界面的默认实验：

```bash
python experiment.py
```

默认参数为 5 个随机点、每点 2 秒、600 帧。画面中：

- 绿色：全部目标点；
- 红色：当前目标；
- 蓝色：右手 TCP；
- 黄色线：当前末端位置误差。

无界面 CPU 验证：

```bash
python experiment.py \
  --viewer null \
  --device cpu \
  --num-frames 600 \
  --target-count 5 \
  --target-hold 2.0 \
  --metrics-path tracking_results.csv \
  --quiet
```

若机器没有 NVIDIA GPU，启动时可能出现一行 `no CUDA-capable device`，随后指定 `--device cpu` 仍可正常运行。

## 3. 控制方法

右臂控制关节为肩部 3 个、肘部 2 个、腕部 2 个，共 7 自由度。

1. 在 H1_2 右手可达空间中随机采样世界坐标目标；
2. MuJoCo 用 TCP 位置误差和位置雅可比迭代求解，阻尼最小二乘公式为 `dq = Jᵀ (J Jᵀ + λ²I)⁻¹ dx`；
3. 对关节角做限位，只接受 IK 误差不超过 2 mm 的目标；
4. Newton 中用 smoothstep 平滑插值关节目标；
5. `ControllerJointImpedance` 以 `Kp=25`、`Kd=10` 做低刚度 PD，并启用重力补偿和惯量解耦；
6. 肩、肘、腕分别做力矩限幅，防止低惯量腕关节数值发散；
7. 后 25% 时间作为稳定段，统计末端 RMS、最终误差和最大误差。

机器人基座目前固定。这让实验先专注于“抓取前的手臂到达”，避免尚未加入全身站立控制器时机器人摔倒。外观上机器人仍站在桌旁。

## 4. 已验证结果

项目中的 `mujoco_newton_tracking_example.csv` 是在 CPU、随机种子 7、5 个目标、每目标 2 秒条件下的实际运行结果：

- 5/5 个随机目标均由 MuJoCo IK 成功求解；
- MuJoCo IK 误差为 0.91–1.71 mm；
- Newton 仿真中的最终 TCP 误差为 1.7–3.8 mm；
- 稳定段 RMS 为 3.5–9.7 mm。

这些数字不是写死的示例值，而是运行 `experiment.py` 后生成的。

## 5. 接触和后续抓取

当前默认关闭碰撞接触，桌上物块设置为运动学刚体。这是为了先独立验证老师要求的 IK 和手臂控制精度。

可用下面的参数启用桌面、物块和机器人接触，同时让物块成为动态刚体：

```bash
python experiment.py --enable-contacts
```

当前版本还没有执行“闭合手指并抬起物块”的完整抓取。下一步可以直接复用现有环境、IK 和控制器，把随机单点改为四阶段状态机：

1. `pre_grasp`：到物块侧前方或上方；
2. `grasp`：移动到物块抓取位姿；
3. `close`：闭合手指并检查接触；
4. `lift`：向上抬升并检查物块是否跟随。

正式抓取时还应加入手掌姿态 IK、手指控制和简化碰撞代理。

## 6. 修改场景

在 `grasp_env.py` 的 `GraspSceneConfig` 中修改：

- `robot_position`：机器人基座位置；
- `table_center`、`table_size`、`table_top_height`：桌子；
- `block_size`、`block_xy`：物块。

坐标系为右手系、Z 轴向上，单位采用 SI 制。

## 7. 模型来源

`assets/h1_2/` 来自 Unitree 官方 `unitreerobotics/unitree_rl_gym` 仓库的 `resources/robots/h1_2`，固定提交：`276801e46c5d433564f24658bac64f254b7d2d4b`。

模型及网格资产的权利和使用条件归原作者/权利人所有；分发或商用前请核对上游许可。

## 8. 墙面开关场景（新增）

前面的桌面场景文件保持不变，新增了以下文件：

- `wall_switch_env.py`：H1_2、墙体、开关底座和可按压按钮的 Newton 环境类；
- `switch_experiment.py`：复用 `robot_controller.py` 中的 MuJoCo IK 和 Newton PD，生成墙前随机可达目标并追踪；
- `assets/switch/wall_switch.xml`：墙面开关的 MuJoCo 几何参考模型。

运行墙面开关场景：

```bash
python switch_experiment.py
```

无界面 CPU 验证：

```bash
python switch_experiment.py --viewer null --device cpu --num-frames 600 --target-count 5 --target-hold 2.0
```

当前开关由墙体、四边凹槽框和嵌入式黑色翘板按钮组成。按钮绕 Y 轴转动：上端按下和下端按下是两个不同的状态，分别对应 `ON/OFF`。环境类提供 `set_switch_state(True/False)`，下一步再把它接到机器人靠近、接触、按压和状态确认的控制状态机。

## 9. 统一 H1_2 模型来源

机器人本体与 FTP 灵巧手已经拆分：`assets/h1_2_ftp/h1_2_robot.xml` 通过 MuJoCo `attach` 在左右腕部挂接 `ftp_hands.xml` 中的对应手模型，编译后的刚体和关节名称保持不变。`robot_controller.py` 的 MuJoCo IK 使用这个模块化模型。由于 Newton 1.8 的 MJCF 导入器尚不展开 `attach`，两个 Newton 环境暂时读取保留的扁平兼容文件 `scene_h1_2_with_FTP_hand.xml`，避免动力学模型静默漏掉手指。

可直接在 MuJoCo 中打开 `assets/h1_2_ftp/scene.xml`。该场景在组合后的机器人之外增加了地面、固定桌子和一个质量为 0.15 kg 的动态抓取物块。桌面顶面高度、物块尺寸和位置与 `GraspSceneConfig` 的默认值一致。

## 10. 随机物块抓取基线（新增）

新增 `grasp_perception.py` 和 `grasp_experiment.py`。当前识别器 `GroundTruthObjectPose` 用仿真真值模拟唯一目标识别，接口输出物块位姿；以后可替换为 FoundationPose 或 DexGrasp 的推理接口。抓取实验随机放置较小物块，依次执行预抓取、接近、闭合手指和抬升，并用物块高度是否上升判断是否抓住。

正式实验不再使用拇指/中指双目标点联合 IK，也不再叠加掌根退让、向身体偏移或强制掌心朝下等旧目标。预抓取位置直接使用调节器保存的掌心相对物块平移 `[-0.00411561, 0.02353112, 0.04673176] m`，并根据物块实时偏航转换到世界坐标。右臂用三组确定性初值求解该位置，选择关节限位余量最大的分支；示教完整旋转超出整机腕部限位，因此掌心方向采用该位置下的可执行 IK 方向。

到达示教预抓取位置后，手掌保持方向不变并竖直下降 10 mm，再用 3 秒 smoothstep 缓慢闭合手指。Viewer 会显示 `grasp/tcp_target_error_m` 和 `grasp/max_joint_error_deg`，用于判断当前等待原因。

左右臂控制器每个周期都使用 Newton 逆动力学计算并叠加 `g(q)` 重力补偿，输出力矩按 MJCF 中各关节的 `actuatorfrcrange` 限幅。右臂执行抓取；左臂保持初始姿态并持续补偿自身重力。物块位于经过批量 IK 验证的右臂可达区域。

抓取任务使用直接关节阻抗加重力前馈，不启用质量矩阵惯量解耦。当前 FTP 腕部惯量较小，启用惯量解耦会把腕滚转的 PD 力矩缩得过小，导致预抓取长期无法到位；墙面开关实验仍可保留原控制器默认设置。

合指阶段右臂始终保持抓取关节目标，手指从示教预张手型（拇指根部 0.253 rad）缓慢插值到闭合手型。物块在整个抓取实验中都是受重力和桌面支撑的动态刚体，程序不会直接改写物块位姿，也不会把它绑定到手掌。接触门控根据物块局部接触坐标识别 `±X/±Y` 平面；只有拇指接触局部 `-X` 面，食指、中指、无名指和小指全部接触严格正对的 `+X` 面，且五指接触连续保持 10 帧、腕部变化不超过 5°时才允许抬升。反向的 `+X/-X` 组合、顶面、底面、相邻面以及同一根手指的多个碰撞点都不能代替该条件。抬升途中若连续 8 帧失去任一手指接触或严格对立面关系，手臂会停止抬升并回到抓取位重新夹持。

持物动力学实测约有 30 mm 的稳态跟踪差，因此抬升命令设为 130 mm，成功门限仍为物块实际升高至少 80 mm。到达门限前状态机会持续保持抬升目标，不再因为固定时长结束而提前报告失败。Viewer 中的 `grasp/lift_height_m` 显示实际抬升高度。

运行：

```bash
python grasp_experiment.py
```

有可用 CUDA 设备时也可显式添加 `--device cuda:0`。

可以通过 `--block-yaw-range-deg` 修改物块随机朝向范围。例如：

```bash
python grasp_experiment.py --block-yaw-range-deg 15
```

CPU 调试时可用 `--sim-substeps 2` 降低每帧接触求解开销；正式抓取建议保留默认的 8 个子步并使用 GPU。

实验默认开启接触，GPU 上运行更合适。`grasp_perception.py` 是感知替换点，`robot_controller.py` 和 Newton 环境不需要因为接入视觉模型而重写。

## 11. 独立手—物块姿态调试工具

`assets/h1_2_ftp/right_hand.xml` 从 FTP 原始模型中只抽取右手子树；`assets/h1_2_ftp/hand_debug_scene.xml` 只包含独立右手、带 freejoint 的动态物块、桌子和地面。它们用于先调手型和相对位姿，再把结果带回整机抓取实验。

启动图形调试器：

```bash
python tools/mujoco_pose_tuner.py
```

控制窗口可以调整手基座和物块的 XYZ/RPY，以及所有手指关节；MuJoCo Viewer 同步显示结果。“暂停编辑”状态直接预览运动学姿态；点击“运行物理”后，工具固定手基座并用 PD 驱动手指，物块仍受重力、碰撞和摩擦影响。可在闭合手指后提高 `hand Z`，通过接触点数量和物块中心高度检查是否真正抓牢。姿态可以保存为 JSON 或再次载入。

当前示教的预抓取姿态保存在 `hand_debug_pregrasp.json`，并写入调试场景的 `tuned_pregrasp` keyframe；默认启动工具时会自动加载。保存新姿态时，JSON 会自动记录 `hand_base` 和 `right_palm_force_sensor` 相对物块的位姿，不需要再从截图手工相减。该独立手姿态超出当前 H1_2 右腕完整 6D 可达范围，因此整机执行前必须经过 retargeting 投影，不能直接作为右臂关节目标。

也可以导入其他带“手 freejoint”和“物块 freejoint”的 MJCF：

```bash
python tools/mujoco_pose_tuner.py path/to/scene.xml \
  --hand-freejoint hand_freejoint \
  --object-freejoint block_freejoint
```

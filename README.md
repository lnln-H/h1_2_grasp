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

# 机器人仿真项目的架构与设计原则

一个机器人仿真项目至少要回答四个问题：**世界是什么样的？机器人能做什么？任务希望它做什么？我们怎样判断它是否完成？** 这份文档用本仓库的 H1-2 操作任务说明如何组织这些问题，也说明为什么要这样分层。

读者应了解 Python 和机器人关节、位置、速度与力矩的基本概念。本文以现有实现为准；遇到计划中的训练能力或尚未支持的后端，会明确说明。

## 1. 从闭环看整体架构

机器人控制不是一次函数调用，而是不断重复的过程：观察世界、决定动作、执行动作，再观察变化。

```mermaid
flowchart LR
    M[机器人模型与场景 XML] --> B[场景装配]
    P[Hydra 配置] --> B
    B --> E[仿真环境]
    E -->|状态和传感器观测| T[任务逻辑]
    T --> I[任务侧运动学与逆解]
    I -->|关节目标| E
    E -->|目标限速和 PD 力矩| S[Newton 物理求解]
    S -->|下一状态和接触| E
    E --> V[Viewer 和结果记录]
```

这个图同时展示了**数据流**和职责边界：

- **模型与场景**定义物理世界：机器人、桌子、物体、质量、关节、碰撞几何、相机等。
- **环境**管理世界状态并提供交互接口：接收动作、推进仿真、返回观测。
- **任务**决定要完成什么，何时切换阶段、成功或失败；也决定初始条件，例如物块采样区域。
- **运行器**在任务与环境之间推进循环，并负责试验之间的重置与结果记录。
- **任务侧运动学**根据观测和任务目标求解逆运动学，生成关节目标。
- **追踪控制器**属于环境，依据关节目标与当前状态计算 PD 力矩。
- **求解器**根据力、约束和接触计算物理状态如何变化。
- **Viewer 与日志**帮助我们观察和复现实验。
- **配置**组织模型路径、频率、控制参数、场景和任务参数。

箭头是交互方向，不表示所有代码应该放在一个文件里。任务需要观测与动作，不需要持有求解器；Viewer 需要显示状态，不应该决定任务是否成功。这样的边界让学生可以单独研究控制算法、场景和仿真行为，也便于定位错误。

当前项目使用 **Newton `SolverMuJoCo` 的原生 MuJoCo CPU 后端**推进整机物理，Newton ViewerGL 显示场景。接触显示模块提供 Newton 设备接口的适配，但整机环境尚未支持 GPU 后端，不能据此认为 GPU 仿真已经完成。

## 2. 推荐的目录结构

一个可扩展的机器人仿真项目可以按以下方式组织；右侧是本仓库的实际对应位置：

```text
config/                  实验、场景、控制、物理与 Viewer 的配置
experiments/             学生主要开发的任务策略与实验入口
scripts/                 独立工具，例如手部抓姿调试
src/h1_2_wbc/
  assets/                机器人、手和场景的 XML、网格与来源
  envs/                  场景装配、仿真环境与状态接口
  controllers/           环境侧 PD 追踪、独立手 PD 与手指 IK
  kinematics/            任务侧右臂雅可比转置 IK
  perception/            从传感器观测提取目标信息
  tasks/                 任务侧运动学与目标生成（含 TaskMotion）、独立手抓取状态机
  runtime/               整机仿真循环与独立手调姿运行时
  apps/                  运行入口、Viewer、录制与显示
```

这不是要求所有项目使用同样的目录名。关键是每个模块应有清晰的责任和数据接口，避免一个脚本同时定义机器人、创建桌子、运行求解器、控制关节、判定成功并处理窗口按键。

在本项目中，后续学生开发整机任务最常修改的文件是 [newton_grasp.py](../experiments/newton_grasp.py) 和 [newton_switch.py](../experiments/newton_switch.py)。共享包提供它们所使用的环境和工具；逐文件索引见[项目结构](architecture.md)。

## 3. 模型和场景：描述世界，而不是描述策略

### 机器人模型

机器人模型定义“机器人是什么”：

- 刚体及其连接关系，关节的类型、方向和范围。
- 每个刚体的质量、惯量、视觉几何和碰撞几何。
- 哪些关节有电机、力矩上限是多少，哪些关节通过传动关系跟随。
- 传感器或工具点安装在机器人何处。

本仓库的身体和双手分别保存在 [assets/h1_2/](../src/h1_2_wbc/assets/h1_2/)，由 [models.py](../src/h1_2_wbc/models.py) 装配。每只 FTP 手有 6 个主动关节，其他关节通过 XML 的 equality/mimic 关系跟随。模型中区分主动与从动关节，是为了让控制器只命令真实的执行器，避免对同一套传动重复施加控制。

视觉几何用于显示外观；碰撞几何用于接触计算。躯干可以用较简单的几何近似以降低计算成本，手与物体接触的位置则需要足够准确。外观正确不等于碰撞几何正确，质量和惯量也不能从图片判断。

### 场景模型

场景定义“机器人在什么世界里工作”。[grasp.xml](../src/h1_2_wbc/assets/scenes/grasp.xml) 定义桌子和物块；[switch.xml](../src/h1_2_wbc/assets/scenes/switch.xml) 定义墙面和开关；公共地面和传感器附件也有独立 XML。

场景和机器人分开有两个实际好处：同一个机器人可以复用于抓取、按开关等不同任务；修改桌子时不必重新维护机器人关节和质量。项目通过 [build_scene.py](../src/h1_2_wbc/envs/build_scene.py) 读取机器人、场景和传感器 XML，应用配置后生成本次场景。

例如，MuJoCo 的 box `size` 是**半尺寸**。抓取物块的 `.0375 .08 .035` 对应 7.5 × 16 × 7 cm。修改物块尺寸时，应同时检查质量、初始高度、碰撞和视觉算法使用的尺寸先验。

生成场景保存在 `outputs/<task>/scene/scene.xml`，适合用来检查最终配置；它是运行产物，会重新生成。需要长期保留的几何变更应写入源 XML 和相应配置。

## 4. 环境：管理状态与物理交互

环境回答“给定一个动作，世界下一步会怎样”。[WorkbenchEnvironment](../src/h1_2_wbc/envs/workbench.py) 提供 Gymnasium 风格接口：

```python
observation, info = env.reset(seed=0)
observation, reward, terminated, truncated, info = env.step(action)
```

`reset()` 恢复初始状态；`step()` 接收动作、推进一个控制周期并返回结果。环境应确保观测、动作、关节顺序和单位有明确含义，任务才能在不操作求解器内部状态的情况下使用它。

`reset(options=...)` 的选项描述**初始条件**而不是运行中的状态：`joint_position` 设置身体
关节初始位置，`object_position` 和 `object_quaternion` 设置物块的世界位姿（四元数为
WXYZ，会归一化），未给出的项沿用场景 XML 中的初值。随机化由任务决定——`reset_options(rng)`
从配置的区域内采样并返回这些选项，环境只负责应用。这样“采样范围”属于任务与配置，
“如何写入初始状态”属于环境，两者修改时互不影响。

当前动作包含两组关节目标位置：

```python
action = {
    "joint_position": body_targets,
    "hand_position": hand_targets,
}
```

对应顺序分别由 `robot_joint_names` 和 `hand_joint_names` 提供，位置单位为弧度。完整场景的 `qpos`、`qvel` 还可能包含物块、浮动基座或从动关节；不要假定它们与动作数组具有相同顺序。任务侧使用的状态快照定义在 [interaction.py](../src/h1_2_wbc/envs/interaction.py)，包含时间、关节、接触、物体状态和可选相机观测。

本项目的 `step()` 先对关节目标限速，再用配置的 PD 增益计算力矩：

```text
力矩 = Kp × (限速后的目标位置 - 当前关节位置) - Kd × 当前关节速度 + 重力前馈
```

双臂重力前馈默认开启，每个控制周期更新；力矩再按电机限制裁剪，之后由 Newton 求解。PD 增益来自 [controller/pd.yaml](../config/controller/pd.yaml)，不随每个动作发送。这样任务只需表达期望位置，环境集中维护执行器限制和物理推进；要研究动态增益或直接力矩控制，则需要明确设计并同步修改动作空间、环境和控制器。

**Gymnasium 接口不等于已经实现强化学习任务。** 当前基础环境返回零奖励，也不自行终止或截断。实际训练还需要任务 wrapper 定义奖励、成功/失败终止、时间截断以及适合算法的动作范围或归一化。现有状态机实验是控制任务示例，不是训练代码。

### 状态从哪里来

Newton 导入 XML 后，内部对象名称和顺序可能与源模型不同。环境按名称建立映射；源 MuJoCo `MjModel/MjData` 用于运动学、相机等镜像计算，实际动力学由 Newton 的 `SolverMuJoCo.step()` 推进。状态、力矩和接触都应以实际求解过程为依据，不能在任务中通过直接改写物体位姿来“完成”操作。

## 5. 任务与控制器：决定做什么，怎样产生动作

### 任务负责目标、阶段和评价

任务逻辑接收状态，输出动作，并决定何时完成。[GraspTask](../experiments/newton_grasp.py) 的主要阶段是观察、预抓取、接近、闭指、试抬、抬升、保持、放回和释放；[SwitchTask](../experiments/newton_switch.py) 则负责观察、对准、按压、撤回与复核。两者各自维护失败原因和事件。

拆成阶段的价值在于：每一步都可以单独观察输入、目标和失败条件。例如“看到物块”“手接触物块”“拇指与手指对向接触”“物块跟随抬升”是不同事件；出现接触点不代表抓取成功。

现有任务与运行器的约定包括：

| 成员 | 责任 |
| --- | --- |
| `camera_request(state)` | 声明是否需要物块或开关的视觉观测。 |
| `act(state)` | 基于当前状态更新任务并返回动作。 |
| `stage`、`finished`、`success`、`reason`、`events` | 描述阶段和执行结果。 |
| `result_details(state)` | 返回任务特有的结果字段。 |

任务构造函数接收机器人模型、元数据和配置；`reset_options(rng)` 指定场景初始条件（物块位置与朝向），`initial_joint_positions(state)` 计算初始关节位置，`reset(state)` 初始化任务，重置时重新创建。若添加新任务，可以参考现有实验中的类实现这些约定，再通过 `run_experiment(config, task_factory)`（[apps/workbench.py](../src/h1_2_wbc/apps/workbench.py)）接入共享运行循环。当前 [experiments/launch.py](../experiments/launch.py) 只分发 grasp 和 switch；新实验可以先使用自己的 `python -m experiments.<模块名>` 入口。

阶段推进不要写成“时间到了就算到位”。抓取任务用 `_motion_ready(target)` 同时检查
末端位置、末端朝向、关节误差和速度是否都在容差内，超时则明确失败。不同阶段对精度的要求
不同：传输途中的中间点只需大致到位，而闭指前的目标位姿必须准确，因此该检查允许传入
更松的容差，用于途中路点；对所有路点都用最严的容差会让手臂在不可达的位置上反复等待。
放宽某个判据前，应确认失败是“收敛太慢”还是“根本到不了”——后者靠放宽判据只会把问题
转移到下一阶段。

设计判据时应写清信息来源。默认保存抓姿路径使用 `object_position` 仿真真值定位；备用视觉路径通过腕部 RGB-D 估计目标，真值也用于评价抬升。若策略直接使用真值，应在实验报告中说明，不能将其描述为纯视觉策略。

### 任务求解目标，环境追踪目标

任务持有的 [TaskMotion](../src/h1_2_wbc/tasks/motion.py) 将任务请求转成关节目标：`move()` 用右臂 IK 求解指定工具点位置，`set_hand()` 设置手型，`close_from_current()` 从测量关节角增加屈曲目标并保持拇指 yaw，`action()` 返回身体和手部目标数组。

任务侧运动学与环境中的 [JointPDTracker](../src/h1_2_wbc/controllers/joint_pd.py) 分属不同层次：前者决定**希望关节到哪里**，后者根据目标与当前状态计算**施加多大力矩**。将它们区分，可以分别调试路径、IK、关节跟踪和接触，而不是把所有问题都归因于“控制器不好”。

## 6. 运行循环、时间与 Viewer

实验入口 [apps/workbench.py](../src/h1_2_wbc/apps/workbench.py) 创建 [WorkbenchSimulation](../src/h1_2_wbc/runtime/workbench.py)，然后依次调用 `make_task()` 和 `simulate()`。仿真循环每轮处理输入、推进控制、调用 Viewer 的 `render()`，并记录结果。

默认时序如下：

| 环节 | 频率 | 作用 |
| --- | --- | --- |
| 物理步进 | 500 Hz | 每个子步 2 ms，用于动力学与接触求解。 |
| 控制更新 | 50 Hz | 每 20 ms 更新关节目标；PD 力矩在每个物理子步重新计算。 |
| 显示目标 | 50 Hz | Viewer 尝试按该频率刷新；实际显示速度取决于计算负载。 |
| 腕部相机普通采样 | 上限 20 Hz | 使用缓存控制普通请求频率；任务也可以请求强制采样。 |

物理频率必须是控制频率的整数倍。区分这些频率是为了避免“画面很流畅”被误认为接触求解足够稳定，也避免改变显示频率时意外改变物理行为。

[workbench_viewer.py](../src/h1_2_wbc/apps/workbench_viewer.py) 负责创建窗口、按键、相机和接触显示。它自己判断何时绘制；无窗口模式使用空 Viewer，仿真循环仍可调用 `render()`。窗口尺寸、视角、按键和显示选项由 [viewer/default.yaml](../config/viewer/default.yaml) 配置。Viewer 不负责推进物理或判断任务成功。

### 试验循环与外层循环

`simulate()` 里有两层循环，区分它们才能正确理解“一次运行”和“一次试验”：

```text
外层：while viewer.is_running()        # 窗口关闭即整体结束
        若本次试验结束（成功、失败或超时）：
            记录结果 → 若还有试验额度则重置并开始下一次
                     → 否则无窗口退出，交互窗口冻结最终场景
        否则：推进并渲染一帧
```

内层是每个控制周期的推进，外层是试验之间的切换。一次“试验”（trial/episode）指一次
`reset` 到任务结束之间的完整过程；`run.seconds` 是**单次试验**的时限，不是整个运行的时限。
`run.episodes` 决定跑几次；只有尚有后续试验时才重新采样物块位姿并重置环境。

结束条件集中在 `_run_finished()` 一处判断：试验次数用完后，无窗口运行结束；交互模式下
`run.keep_window_open=true` 时，最后一个试验结束后冻结物理并保留最终场景。此时只有按 R
才会重新初始化当前试验，关闭窗口则保存结果并退出；没有用户操作时机器人和物块不会变化。

重置本身分两步：先用 `reset_options(rng)` 采样物块位姿，再重置关节，然后再次应用该位姿。
重采样只发生在试验边界，因此同一次试验内物块不会跳变；同一 `run.seed` 下采样序列可复现。
录制按试验分段，后续试验写入带编号的文件名，而不是把多次试验连成一条视频。

## 7. 配置和资产：参数应该放在哪里

Hydra 配置把可调参数从执行逻辑中分离。学生应能在不改求解器源码的情况下调整频率、重力、增益和任务阈值，同时保留运行记录。

| 想改变的内容 | 主要位置 |
| --- | --- |
| 抓取路径、阶段时间、成功判据 | [task/grasp.yaml](../config/task/grasp.yaml) 与 [newton_grasp.py](../experiments/newton_grasp.py) |
| 物块采样区域与朝向范围 | [task/grasp.yaml](../config/task/grasp.yaml) 的 `object_xy_region`、`object_yaw_range` |
| 开关路径、目标状态和阶段 | [task/switch.yaml](../config/task/switch.yaml) 与 [newton_switch.py](../experiments/newton_switch.py) |
| PD 增益、关节限速、IK 与手型 | [controller/pd.yaml](../config/controller/pd.yaml)、[tasks/motion.py](../src/h1_2_wbc/tasks/motion.py) |
| 重力、频率、碰撞和求解器 | [simulation/mujoco.yaml](../config/simulation/mujoco.yaml) |
| 场景路径、机器人初始位姿、相机 | [scene/grasp.yaml](../config/scene/grasp.yaml)、[scene/switch.yaml](../config/scene/switch.yaml) |
| 桌子、物块、开关的几何与质量 | [assets/scenes/](../src/h1_2_wbc/assets/scenes/) 中的源 XML |
| RGB-D 识别 | [perception/rgbd.yaml](../config/perception/rgbd.yaml)、[perception/wrist.py](../src/h1_2_wbc/perception/wrist.py) |
| 窗口、接触显示与按键 | [viewer/default.yaml](../config/viewer/default.yaml)、[apps/workbench_viewer.py](../src/h1_2_wbc/apps/workbench_viewer.py) |

运行时可用 `key=value` 覆盖配置，并用 `--cfg job --resolve` 查看最终值。例如：

```bash
uv run python -m experiments.newton_grasp --cfg job --resolve
uv run python -m experiments.newton_grasp run.headless=true run.seconds=1 controller.hand.kp=10
```

场景构建器会把公共接触配置应用到符合条件的碰撞几何。因此，只在某个源 XML 几何上修改摩擦，可能被构建过程覆盖；应同时查看配置和生成后的场景。调试碰撞时先确认碰撞掩码、实际接触与约束力，再研究摩擦、步长或增益。接触点并不自动意味着产生了足够抓持力。

## 8. 后续开发时应该怎样改

### 完成现有抓取或开关任务

从对应的 `experiments/` 脚本开始，阅读各阶段的进入条件、使用的观测、动作和退出条件。若只是改变阶段时间或路径偏移，优先检查对应任务配置；若要改变策略，再修改任务脚本或控制器。记录失败阶段和原因，结合腕部图像、接触、物体轨迹与力矩分析，不要为了让结果变绿而放宽判据或直接移动物体。

想评估“换到别的物块位置还能不能抓”，只需改 `object_xy_region` 和 `object_yaw_range` 并用
`run.episodes` 多次试验，不必改代码。扩大区域时要先确认新范围仍在桌面上、在可达范围内，
否则失败的原因会从抓取策略变成不可达，成功率下降并不说明策略变差。

目前默认固定基座且开启重力与双臂电机重力前馈，抓取使用保存的相对抓姿和物块真值；开关任务曾因腕部视觉无法识别完整面板而失败。基础环境能运行不代表两项任务已完成。应以当前运行记录为准，重新验证后再报告效果。

### 更换或增加场景

在 `assets/scenes/` 中定义场景 XML，在 `config/scene/` 配置路径及机器人初始位姿，然后用 `build_scene.py` 生成并检查最终 XML。新场景需要考虑几何、质量和惯量、碰撞掩码、关节、传感器与机器人初始状态。

现有环境会按名称识别 `object`、`switch_hinge` 等对象，并为开关实现双稳态被动力矩；任务和感知还依赖工具点、相机及部分对象名称。新增 XML 并不会自动适配现有任务：需要核对这些约定，必要时扩展环境、感知和任务。

### 修改仿真接口或物理行为

当现有接口无法表达需要的传感器、动作或机构时，修改 [envs/workbench.py](../src/h1_2_wbc/envs/workbench.py) 和相关数据结构，并同步检查：

1. 观测的定义、单位、数据类型，以及 `observation_space`、状态快照和重置。
2. 动作的含义、关节名称和顺序，以及 `action_space`、控制器与执行器限制。
3. XML 到 Newton 的模型映射，实际求解器使用的物理参数和接触。
4. 控制频率、物理子步和重置后状态是否一致。
5. 对任务或训练代码的影响，以及新的行为是否有可验证的结果。

例如需要新传感器时，不只是在任务里添加一个字段：还要在模型中定义它、从环境读取并同步状态、将数据加入清晰的观测接口，最后用已知场景验证它测到的内容。

### 修改浮动基座或后端

默认生成场景时固定骨盆。`standing_grasp` 预设同时启用浮动基座和 50 Hz 下肢策略。
站立视觉抓取的运行步骤见[日常运行命令](run_standing_grasp.txt)。

若以后迁移 GPU 后端，也需要验证模型导入、状态和关节映射、控制信号、接触、传感器和数值结果。替换 Viewer 或接触显示接口不等于已完成物理后端迁移。

## 9. 可复现与验证是架构的一部分

一个仿真项目不仅要能跑，还应能说明**运行了什么、观测到了什么、成功是什么意思**。当前默认结果目录 `outputs/grasp/` 或 `outputs/switch/` 包含解析后的 `config.yaml`、生成的 `scene/scene.xml`、`last_run.json` 和 `telemetry.csv`。并行或对照实验应覆盖 `run.output_dir`，防止结果互相覆盖。

`run.episodes>1` 时还会写出 `episodes.json`，每次试验一条记录，包含该次的物块初始位姿、
结束阶段、是否成功、失败原因、仿真与物理步数以及阶段事件。`last_run.json` 则追加
`episodes_run`、`episodes_succeeded`、`episodes_timed_out`、`success_rate` 等汇总，
`telemetry.csv` 首列为 `episode`。报告成功率时应说明试验次数和采样范围：单次或少量试验的
成功率噪声很大，且同一区域的不同位置难度并不相同（例如抓取区域靠近机械臂工作空间边缘的
位置更容易失败）。因此只看总成功率不够，应结合 `episodes.json` 中失败位置和失败阶段一起判断。

基本验证命令：

```bash
uv sync --python 3.12 --extra newton --extra vision
uv run python -m experiments.verify_model
uv run python -m experiments.verify_workbench task=grasp
uv run python -m experiments.verify_workbench task=switch
uv run python -m experiments.newton_grasp run.headless=true run.output_dir=outputs/grasp_baseline
uv run python -m experiments.newton_switch run.headless=true run.output_dir=outputs/switch_baseline
```

模型和环境验收通过，只说明对应的导入、接触、时序和重置等检查通过；任务是否成功，仍需查看任务结果、失败原因、阶段事件、接触和物体运动。改变一个重要假设后，例如模型尺寸、物理步长、接触配置或控制接口，应重新验证受影响的部分。

实际开发中先建立可重复的基线，再一次改变一类因素，保留配置与输出，对比结果。这样才能区分策略问题、模型问题、感知问题和数值问题。

配置字段见[配置说明](../config/README.md)。

## 10. 动手写一个最小任务


在仓库中新建 `experiments/hold_pose.py`。这个任务复用抓取场景和 `TaskMotion`，保持当前控制目标一秒后结束。

```python
import hydra

from h1_2_wbc.apps.workbench import run_experiment
from h1_2_wbc.configuration import CONFIG_DIR
from h1_2_wbc.tasks.motion import TaskMotion


class HoldPoseTask:
    def __init__(self, model, metadata, config):
        self.motion = TaskMotion(model, metadata, config)

    def reset_options(self, rng):
        return {}

    def initial_joint_positions(self, state):
        return self.motion.reset(state)

    def set_hand(self, closure):
        self.motion.set_hand(closure)

    def reset(self, state):
        self.motion.update(state)
        self.start = state.time
        self.stage = "HOLD"
        self.finished = False
        self.success = False
        self.reason = ""
        self.events = []

    def camera_request(self, state):
        return None, False  # 本任务不请求图像

    def act(self, state):
        self.motion.update(state)
        if state.time - self.start >= 1.0:
            self.stage = "DONE"
            self.finished = self.success = True
            self.events.append({"time": round(state.time, 3), "stage": self.stage})
        return self.motion.action()

    def result_details(self, state):
        return {"hold_time_s": state.time - self.start}


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="config")
def main(config):
    run_experiment(config, HoldPoseTask)


if __name__ == "__main__":
    main()
```

运行后查看结果。

```bash
uv run python -m experiments.hold_pose run.headless=true run.seconds=2 run.output_dir=outputs/hold_pose
cat outputs/hold_pose/last_run.json
```

应看到 `stage` 为 `DONE`、`success` 为 `true`，仿真时间约为 1 秒。由于该示例将“运行够一秒”定义为成功，它**不代表**机器人完成了抓取或维持了指定误差。真实任务需要根据目标、测量状态、接触和超时设计判据。

接下来可尝试只改任务侧：在不改变环境的情况下，让手从张开变为闭合，记录状态阶段，再尝试使用 `task.motion.move(...)` 移动右手。IK 目标不可达时会抛出错误；先检查工作空间、目标姿态和关节限制。新建完整场景任务时，还需要提供适合该场景的 `config/task/`、`config/scene/` 和 XML；`experiments/launch.py` 当前只分发 grasp/switch，新任务可先通过 `python -m experiments.<模块名>` 直接运行。

## 11. 动手改场景

以抓取为例，复制 `src/h1_2_wbc/assets/scenes/grasp.xml` 为 `grasp_student.xml`，
修改桌子位置或物块定义，再通过 Hydra 指定新场景。箱体的 MuJoCo `size` 是半尺寸，
物块尺寸应与使用的抓姿模板和视觉网格对应。

```bash
uv run python -m experiments.newton_grasp scene.xml=scenes/grasp_student.xml \
  run.headless=true run.output_dir=outputs/grasp_student
```

运行前可追加 `--cfg job --resolve` 查看生效配置。另存输出目录便于比较
`scene/scene.xml`、接触和任务结果。需要改环境接口时，检查新增观测或动作如何通过
`WorkbenchState`、`step()` 和任务使用，并运行上面的模型与环境验收。

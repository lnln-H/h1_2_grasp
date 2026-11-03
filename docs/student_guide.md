# 机器人仿真学习与开发指南

这份指南面向刚接触机器人仿真的同学。读完后，你应该能够运行当前实验，沿着代码追踪一次控制循环，并知道完成任务、修改机器人或改变仿真时应该从哪里入手。本文以仓库当前的 H1-2 与 Inspire FTP Hand 为例。

建议先具备 Python、NumPy、坐标系、关节角和力矩的基本知识；不需要预先熟悉 Newton 或 MuJoCo。逐文件索引见[项目结构](architecture.md)，详细配置见[配置说明](../config/README.md)。

## 1. 先运行一个实验

在仓库根目录执行：

```bash
uv sync --python 3.12 --extra newton --extra vision

# 先用短时无窗口运行检查安装和仿真
uv run python -m experiments.newton_grasp run.headless=true run.seconds=1

# 再打开窗口观察整机抓取
uv run python -m experiments.newton_grasp run.camera_window=true run.show_contacts=true

# 开关实验
uv run python -m experiments.newton_switch
```

窗口中的空格暂停，`R` 重置，`O` 张手，`C` 闭手。鼠标中键拖动旋转视角，滚轮缩放。窗口接触显示可在界面的 **Visualization → Show Contacts** 中切换。若使用其他按键，以 [viewer 配置](../config/viewer/default.yaml)为准。

每次运行默认写入 `outputs/grasp/` 或 `outputs/switch/`：

| 输出 | 看什么 |
| --- | --- |
| `config.yaml` | 本次运行实际使用的完整配置。 |
| `scene/scene.xml` | 本次根据机器人、场景和配置生成的最终 MuJoCo 场景。 |
| `last_run.json` | 阶段、成功或失败原因、事件时间、步数和任务结果。 |
| `telemetry.csv` | 时间、阶段、物体位置、手与物体的接触数、最大电机力矩等。 |
| `hydra/` | Hydra 的配置和命令行覆盖记录。 |

做对比实验时，请给每次运行指定不同目录，例如 `run.output_dir=outputs/grasp_trial_a`，否则后一次运行会覆盖同目录的结果。

**当前抓取基线使用仿真真值。** 默认固定基座、开启重力与双臂电机重力前馈，抓取使用保存的相对抓姿及物块真实位置；开关任务可能因腕部 RGB-D 未识别完整面板而失败。这些结果可以作为调试起点，不能把程序能运行或出现接触点当作任务成功。

需要统计成功率时用 `run.episodes` 跑多轮，每次试验都会在机器人右侧的矩形区域内重新采样
物块位置，并在 `[-π, π]` 内重新采样朝向，例如 `run.episodes=10 run.episode_pause=0`。
汇总写在 `last_run.json` 的 `success_rate` 等字段，逐次的时长和失败原因见 `episodes.json`；
用它查清失败集中在哪些位置，比只看一个总成功率更有用。

## 2. 一个机器人仿真由什么组成？

把它理解为一个不断重复的闭环：

```mermaid
flowchart LR
    A[机器人和场景 XML] --> B[场景装配与 Newton 模型]
    B --> C[仿真环境]
    C -->|状态、接触、可选相机观测| D[任务逻辑]
    D --> E[运动学与关节目标控制器]
    E -->|身体与手部关节目标| C
    C -->|限速、PD 力矩、物理步进| C
    C --> F[ViewerGL 和运行日志]
```

- **模型**描述机器人由哪些刚体和关节组成，以及质量、惯量、关节范围、碰撞几何和驱动器等。
- **场景**描述地面、桌子、物体、灯光、开关和传感器等。机器人和场景一起构成可加载的仿真世界。
- **环境**持有仿真状态。它接收动作，把动作转换为驱动力，推进物理，再返回新状态。
- **任务**决定机器人要做什么。例如先观察物块，再接近、闭指、试抬，并在满足条件时报告成功。
- **任务侧运动学**使用逆运动学（IK）生成关节目标；环境中的 PD 追踪控制器将目标转换成力矩。
- **观测与感知**告诉任务发生了什么。观测可能是关节角、速度、相机或接触；感知可以进一步从图像估计物体位置。
- **Viewer 与记录**帮助我们观察和分析仿真，它们显示或保存状态，不决定物理定律。

这个项目用 Hydra 加载配置；XML 描述资产；Newton 导入模型，并由 `SolverMuJoCo(use_mujoco_cpu=True)` 推进物理；Newton ViewerGL 显示整机场景。当前整机环境是 **MuJoCo CPU 后端**，不能因为接触显示模块兼容 Newton 的设备接口就假定整机环境已经支持 GPU。

## 3. 从入口跟踪一次仿真

建议按以下顺序读代码，不需要一开始读完整个包：

1. [experiments/newton_grasp.py](../experiments/newton_grasp.py)：`main()` 读取 Hydra 配置，`run()` 选择抓取任务，`GraspTask` 写任务策略。
2. [apps/workbench.py](../src/h1_2_wbc/apps/workbench.py)：`run_experiment()` 创建 `WorkbenchSimulation`，调用 `make_task()` 和 `simulate()`。
3. [runtime/workbench.py](../src/h1_2_wbc/runtime/workbench.py)：`make_task()` 初始化机器人姿态和任务；`simulate()` 处理交互、执行控制循环并调用 viewer 的 `render()`。
4. [tasks/motion.py](../src/h1_2_wbc/tasks/motion.py)：`move()` 设置末端目标，`action()` 每周期根据观测生成关节增量；[kinematics/ik.py](../src/h1_2_wbc/kinematics/ik.py) 独立实现雅可比转置控制。
5. [envs/workbench.py](../src/h1_2_wbc/envs/workbench.py)：`reset()` 创建初始状态；`step(action)` 转换目标、计算力矩并推进物理；`observe()` 读取接触和可选视觉结果。
6. [apps/workbench_viewer.py](../src/h1_2_wbc/apps/workbench_viewer.py)：窗口创建、按键、接触和相机显示；无窗口时使用相同接口的空 viewer。

每个控制周期的顺序是：任务读取当前 `state` → 任务输出动作 → 环境按配置计算力矩 → Newton 推动物理 → 环境返回新状态 → 运行器调用 `render()`。Viewer 自己决定是否达到显示时间；无窗口时 `render()` 不绘制。暂停窗口时循环仍会处理界面事件，但物理不推进。

默认频率：

| 项目 | 默认 | 含义 |
| --- | --- | --- |
| 物理 | 500 Hz | 每个物理子步 2 ms。 |
| 控制 | 50 Hz | 每 20 ms 更新一次动作；PD 力矩在每个物理子步重新计算。 |
| 显示目标 | 50 Hz | 窗口尝试按此频率刷新，实际帧率取决于运行速度。 |
| 腕部相机采样上限 | 20 Hz | 普通相机请求受缓存频率限制，强制采样请求可绕过缓存。 |

物理频率必须是控制频率的整数倍。显示慢并不自动改变物理步长；实时运行时，窗口可能因算力不足而比真实时间慢。

## 4. 状态、动作和力矩

整机环境有 Gymnasium 风格的交互接口：

```python
observation, info = env.reset(seed=0)
observation, reward, terminated, truncated, info = env.step(action)
```

[envs/interaction.py](../src/h1_2_wbc/envs/interaction.py) 的 `WorkbenchState` 是运行器传给现有任务的状态快照。`qpos`、`qvel` 是完整场景的广义位置和速度，可能包括自由基座、物块以及从动关节；它们不等同于主动关节动作数组。

常用字段：

| 状态字段 | 用途 |
| --- | --- |
| `time` | 当前仿真时间，单位秒。 |
| `joint_position`、`joint_velocity` | 身体主动关节的位置和速度。 |
| `hand_position`、`hand_velocity` | 双手主动关节的位置和速度。 |
| `robot_joint_names`、`hand_joint_names` | 对应数组的关节名称与顺序。 |
| `contacts`、`opposing_contacts` | 求解器的接触及手部对向接触判据。 |
| `object_observation`、`switch_observation` | 按任务请求获取的 RGB-D 感知结果，可能为 `None`。 |
| `object_position`、`switch_angle` | 仿真中的真实状态，可用于评估；设计视觉策略时应明确是否允许用于决策。 |
| `torque` | 最近一次控制周期的实际限幅电机力矩。 |

任务输出的动作是一个字典：

```python
action = {
    "joint_position": body_targets,  # 顺序与 robot_joint_names 一致
    "hand_position": hand_targets,   # 顺序与 hand_joint_names 一致
}
```

角度使用弧度。不要假设数组下标与 URDF、Newton 或 `qpos` 中的下标相同：以环境公布的名称为准。[joints.py](../src/h1_2_wbc/joints.py) 统一维护身体和手部主动关节分组。每只手有 6 个主动关节；从动关节由 XML 中的 equality/mimic 传动约束驱动，不应再作为独立电机重复控制。

环境对目标限速，然后每个控制周期计算：

```text
力矩 = Kp × (限速后的关节目标 - 当前关节位置) - Kd × 当前关节速度 + 重力前馈
```

双臂重力前馈默认开启、每控制周期更新；之后按电机允许范围裁剪力矩。`Kp`、`Kd` 从 [controller/pd.yaml](../config/controller/pd.yaml) 读取；动作中只发送目标位置，不能通过动作动态覆盖增益。直接调用环境时应在 `finally` 中调用 `env.close()`；README 中有一个完整的最小 Gymnasium 调用示例。

基础环境返回零奖励、`terminated=False` 和 `truncated=False`。这只是标准交互形式，不是现成的强化学习任务。要训练策略，还需要单独实现任务 wrapper，定义奖励、成功/失败终止、时间截断，并按所用算法处理动作空间的范围与归一化。

## 5. 学生接下来应该修改哪些文件？

| 想做的事 | 主要修改位置 | 具体关注点 |
| --- | --- | --- |
| 完成抓取任务 | [experiments/newton_grasp.py](../experiments/newton_grasp.py)、[task/grasp.yaml](../config/task/grasp.yaml) | 抓取阶段、观测与接近路径、闭指、试抬和成功/失败判据。 |
| 完成开关任务 | [experiments/newton_switch.py](../experiments/newton_switch.py)、[task/switch.yaml](../config/task/switch.yaml) | 视觉定位、对准、按压、撤回和视觉复核。 |
| 调整手型、手臂 IK 或 PD | [controller/pd.yaml](../config/controller/pd.yaml)、[tasks/motion.py](../src/h1_2_wbc/tasks/motion.py) | 先试配置中的姿态、速度及增益；改变求解或动作生成方式时再改代码。 |
| 调整视觉 | [perception/rgbd.yaml](../config/perception/rgbd.yaml)、[perception/wrist.py](../src/h1_2_wbc/perception/wrist.py) | 颜色/深度阈值、相机几何、目标识别与失败处理。 |
| 移动桌子、物块或开关 | [scenes/grasp.xml](../src/h1_2_wbc/assets/scenes/grasp.xml)、[scenes/switch.xml](../src/h1_2_wbc/assets/scenes/switch.xml) | 位置、尺寸、质量、关节、几何和碰撞掩码。 |
| 改机器人或手模型 | [assets/h1_2/](../src/h1_2_wbc/assets/h1_2/)、[models.py](../src/h1_2_wbc/models.py) | 身体与左右手 XML、关节/电机和 mimic；注意原始官方资产与生成文件的关系。 |
| 改重力、频率或碰撞参数 | [simulation/mujoco.yaml](../config/simulation/mujoco.yaml) | 步长、求解器、重力、摩擦和接触参数。 |
| 改环境接口、物理推进或观测 | [envs/workbench.py](../src/h1_2_wbc/envs/workbench.py)、[envs/interaction.py](../src/h1_2_wbc/envs/interaction.py) | `reset`、`step`、状态空间、动作空间、接触与传感器。 |
| 改窗口或按键 | [viewer/default.yaml](../config/viewer/default.yaml)、[apps/workbench_viewer.py](../src/h1_2_wbc/apps/workbench_viewer.py) | 显示选项、按键映射、渲染与交互。 |

完成现有任务时，优先阅读和修改 `experiments/newton_grasp.py` 或 `experiments/newton_switch.py`。它们是后续实验策略的主要开发脚本；不需要为了改一条抓取路径而修改求解器和 Viewer。

默认保存抓姿路径的主要阶段为 `INITIAL → ELBOW_OPEN → SAFE_LIFT → ABOVE_OBJECT → DESCEND → CLOSE → TEST_LIFT → LIFT → HOLD → DONE`，也可能进入 `FAILED`。读 `tick()` 时要同时看阶段进入条件、使用的观测、下一目标和超时/失败分支。`act(state)` 调用任务逻辑并返回动作；`camera_request(state)` 向运行器请求图像识别；`result_details(state)` 提供任务专属结果。开关任务使用相同接口，但维护自己的阶段和判据。

抓取阶段尤其要区分：看到物块、手碰到物块、拇指和其他手指对向接触、物块跟随抬升、持续保持，这些是不同事件。不要只根据一次接触或物块短暂升高判成功，也不要通过直接改物块位置制造成功。

## 6. 动手：写一个最小任务

下面的例子让机器人保持当前控制目标一秒，然后结束。它复用抓取场景、配置和任务侧 `TaskMotion`，目的是熟悉任务接口，**不是抓取策略**。在仓库中新建 `experiments/hold_pose.py`：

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

运行并检查输出：

```bash
uv run python -m experiments.hold_pose run.headless=true run.seconds=2 run.output_dir=outputs/hold_pose
cat outputs/hold_pose/last_run.json
```

应看到 `stage` 为 `DONE`、`success` 为 `true`，仿真时间约为 1 秒。由于该示例将“运行够一秒”定义为成功，它**不代表**机器人完成了抓取或维持了指定误差。真实任务需要根据目标、测量状态、接触和超时设计判据。

接下来可尝试只改任务侧：在不改变环境的情况下，让手从张开变为闭合，记录状态阶段，再尝试使用 `task.motion.move(...)` 移动右手。IK 目标不可达时会抛出错误；先检查工作空间、目标姿态和关节限制。新建完整场景任务时，还需要提供适合该场景的 `config/task/`、`config/scene/` 和 XML；`experiments/launch.py` 当前只分发 grasp/switch，新任务可先通过 `python -m experiments.<模块名>` 直接运行。

## 7. 动手：修改场景和物理仿真

### 改场景几何

以抓取物块为例，打开 [grasp.xml](../src/h1_2_wbc/assets/scenes/grasp.xml)，找到 `object` 刚体和 `object_geom`。MuJoCo box 的 `size` 是**半尺寸**：当前 `.0375 .08 .035` 对应 7.5 × 16 × 7 cm；`mass=".1"` 是 0.1 kg。`object_free` 允许物块自由运动。

例如要改物块长度，可在副本场景中调整第一个半尺寸，再检查物块初始高度是否仍在桌面上、惯量/质量是否合理。当前视觉定位使用标定后的 RGB-D、物块实物尺寸和工作区范围；改变尺寸、颜色或工作区也可能要求调整感知算法和抓取路径。保留任务代码所需的 `object`、`object_geom`、工具点和相机名称，或同步修改所有引用；仅添加一个 XML 文件不会让现有任务自动适配新对象。

场景配置位于 [scene/grasp.yaml](../config/scene/grasp.yaml) 和 [scene/switch.yaml](../config/scene/switch.yaml)。场景路径相对于包内 `assets/`，可以新建 XML 副本并通过 Hydra 覆盖 `scene.xml`。例如保存为 `src/h1_2_wbc/assets/scenes/grasp_student.xml` 后：

```bash
uv run h1-build-scene task=grasp scene.xml=scenes/grasp_student.xml run.output_dir=outputs/student_scene
uv run python -m experiments.newton_grasp scene.xml=scenes/grasp_student.xml run.output_dir=outputs/student_grasp
```

场景构建器 [build_scene.py](../src/h1_2_wbc/envs/build_scene.py) 装配机器人、场景和传感器，并把配置写入生成 XML。`outputs/.../scene/scene.xml` 是运行产物，下次构建会重新生成；要保留修改，应改资产 XML 或配置。

### 改时间、接触和基座

先用命令行覆盖配置做实验：

```bash
uv run python -m experiments.newton_grasp run.headless=true run.seconds=1 simulation.physics_hz=500 simulation.control_hz=50
uv run python -m experiments.newton_grasp run.headless=true run.seconds=1 simulation.robot.floating_base=true
```

第二条会启用浮动基座；当前没有站立或平衡控制器，重力开启时机器人可能倒下。默认固定基座不等于关闭重力。摩擦、`condim`、`solref`、`solimp`、`impratio` 和求解器设置在 [simulation/mujoco.yaml](../config/simulation/mujoco.yaml)。构建器会把公共接触配置应用到符合条件的碰撞几何；只在某个 XML 碰撞几何上改摩擦，可能被构建配置覆盖。改变物理步长后也应重新评估接触稳定性，不应机械套用另一引擎的参数。

查看接触时，先区分碰撞掩码是否允许碰撞、几何是否真的相交或接触、接触是否产生约束力，再看摩擦与控制目标。黄色接触点本身不证明手提供了足够的抓持力。接触和重力参数调整应配合固定的初始状态、日志和对照运行。

### 扩展环境本身

只有当现有 Gym 接口无法提供所需的状态、传感器、执行器或物理行为时，才需要修改环境：

1. 在 XML 中定义新的几何、关节或传感器；确认生成后的 XML 与后端模型都能正确加载。
2. 如要提供新的观测，在 `WorkbenchState`、`observe()` 中加入数据，并考虑是否需要同步更新 `observation_space`、`_observation_dict()`、重置和结果记录。
3. 如要改变动作，明确控制的是目标位置还是力矩；同步更新 `action_space`、`step()`、关节顺序和控制器。不要把从动手指误当作主动关节。
4. 如要改变物理推进，检查 `step_physics()`、接触和源模型/后端模型的状态映射；源 `MjData` 在这里用于运动学与相机镜像，实际动力学由 Newton 求解器推进。
5. 用下面的验证步骤检查；若引入新的接触或观测语义，还应编写能验证实际行为的针对性检查。

当前环境对场景中是否存在 `object` 和 `switch_hinge` 有特定识别，并在开关场景实现双稳态被动力矩；新机构可能需要自己的环境逻辑。不能假定任何 MJCF 场景都能直接复用现有任务代码。

## 8. 如何验证改动

每次只改变一类因素，并记录命令、配置和输出目录。可按下面顺序检查：

```bash
# 看合并后的配置，确认覆盖真的生效
uv run python -m experiments.newton_grasp --cfg job --resolve

# 验证官方模型、两种场景的导入、接触、时序和重置
uv run python -m experiments.verify_model
uv run python -m experiments.verify_workbench task=grasp
uv run python -m experiments.verify_workbench task=switch

# 使用独立输出目录运行完整任务，观察失败原因和阶段事件
uv run python -m experiments.newton_grasp run.headless=true run.output_dir=outputs/grasp_student
uv run python -m experiments.newton_switch run.headless=true run.output_dir=outputs/switch_student
```

模型和环境验收通过，只能说明相应导入与基础物理检查通过，不能证明抓取或开关任务成功。完整任务应结合 `last_run.json`、阶段时间、`telemetry.csv`、Viewer 的接触显示和物体运动一起判断。结果若标记成功，还应检查成功判据是否确实对应任务目标。

建议的学习顺序：先运行两个基线并解释失败原因；再只改抓取任务配置，比较不同预抓取高度和闭指时序；然后改变一个场景参数，检查生成 XML 和接触；最后再尝试实现自己的任务或修改环境接口。每一步保留基线输出，才能判断变化来自哪里。

# Python 包架构

包名为 `h1_2_scene`，采用 `src/` 布局，使用 `uv sync` 安装。
导入顶层包不会创建窗口、解析命令行、读取抓姿或初始化 Newton。

## 层次与职责

| 层 | 模块示例 | 职责 |
| --- | --- | --- |
| 环境 | `envs.hand`、`envs.workbench`、`envs.newton_grasp`、`envs.newton_switch` | 模型加载、场景配置、物理步进、接触和相机采集 |
| 控制器 | `controllers.ik`、`controllers.newton_arm`、`controllers.workbench`、`controllers.finger_ik` | 目标求解、PD/阻抗、重力补偿、力矩限幅 |
| 感知 | `perception.wrist`、`perception.object_pose`、`perception.adapters` | 将传感器或真值输入转换成目标观测 |
| 任务 | `tasks.hand_grasp`、`tasks.newton_grasp`、`tasks.wall_switch`、`tasks.workbench_grasp` | 执行阶段、接触门控、保持及成功判断 |
| 运行组合 | `runtime.workbench`、`runtime.hand_editor`、`runtime.newton_view` | 连接环境、控制器、感知和查看器 |
| 应用 | `apps.hand_editor`、`apps.workbench`、`apps.display` | 交互、命令行和显示 |
| 外部实验 | `experiments/` | 依赖组装、随机采样、遥测、验收 |

环境不依赖控制器、任务或显示。`WorkbenchController.compute_torques()` 只计算
力矩，由 `runtime.Workbench.step()` 交给环境执行；视觉不再通过多重继承混入环境。
Newton 环境允许注入外力回调，查看器绑定保存在 `runtime.newton_view`。

`NewtonGraspTask` 接受环境、IK、双臂控制器、抓姿和可替换的感知接口，
不创建这些依赖，也不解析参数或绘图。它维持分支已有的 50 Hz 控制周期，
每次任务步进调用环境推进一个周期。

`HandGraspTask` 负责闭合、抬升和保持，`FingerIK` 负责暂停状态的手指拖动。
`runtime.hand_editor.GraspEditor` 保留编辑、保存、暂停恢复和任务回放接口。

## 使用示例

```python
from h1_2_scene.runtime.hand_editor import GraspEditor

editor = GraspEditor("right")
editor.load("grasp_poses/right.json")
editor.start_grasp_test()
for _ in range(250):
    editor.tick(1 / 50)
print(editor.grasp_result)
editor.set_simulating(False)  # 恢复准备好的手和物块位姿
```

```python
from h1_2_scene.runtime.workbench import Workbench
from h1_2_scene.tasks.wall_switch import SwitchTask

workbench = Workbench()
try:
    task = SwitchTask(workbench, on=True)
    while not task.finished and workbench.data.time < 25:
        task.tick()
        workbench.step()
finally:
    workbench.close()
```

Newton 的依赖组装与渲染示例在 `experiments/newton_grasp.py`；验收和 assertions
保留在外部实验中，不作为包的运行依赖。

## 资源与输出

`paths.ASSET_DIR` 在 editable 安装时指向仓库 `assets/`，wheel 安装时指向
包内的 `assets/`。不要用当前工作目录拼接模型路径。

默认示教抓姿位于 `assets/grasp_poses/`，个人抓姿位于工作目录的 `grasp_poses/`。
运行结果和生成场景位于工作目录的 `outputs/`，不会写入安装目录。
可通过 `H1_2_SCENE_WORKSPACE=/path/to/run` 修改工作目录。

修改环境模板或机器人后，运行 `h1-build-scene` 重建工作台场景。
此次架构迁移保留合并分支的模型参数和控制增益。

## 旧文件迁移

| 原文件 | 现在的位置 |
| --- | --- |
| `grasp_env.py`、`wall_switch_env.py` | `envs/newton_grasp.py`、`envs/newton_switch.py` |
| `robot_controller.py` | `controllers/ik.py`、`controllers/newton_arm.py`、`controllers/ftp_constants.py` |
| `grasp_experiment.py` | `tasks/newton_grasp.py` 与外部 `experiments/newton_grasp.py` |
| `hand_grasp.py` | `envs/hand.py`、`controllers/finger_ik.py`、`tasks/hand_grasp.py`、`runtime/hand_editor.py` |
| `environment/` | `envs/workbench.py`、`envs/build_workbench.py`、`assets/workbench/` |
| `controllers/robot.py`、`controllers/vision.py` | `controllers/workbench.py`、`perception/wrist.py`、`runtime/workbench.py` |
| `controllers/tasks.py` | `tasks/workbench_grasp.py`、`tasks/wall_switch.py` |
| `simulation/app.py`、`simulation/display.py` | `apps/workbench.py`、`apps/display.py` |
| `simulation/verify.py` | 外部 `experiments/verify_workbench.py` |

常用根目录命令保留薄转发；重复的库导入转发文件已移除。

## 本次验证

- 左右手五秒回放及暂停恢复，与合并后、重构前的状态逐项一致。
- 完整机器人初始 250 个物理步的关节位置、速度和控制力矩逐项一致。
- Newton FTP 抓取前两个控制周期的关节位置、速度和刚体位姿逐项一致；
  这不代表已重新验证完整 FTP 抓取成功率。
- 墙前到达任务的短程状态和完成目标的统计结果与原实现一致。
- 已保存的 Inspire 右手抓姿仍能抬升约 10 cm。
- FTP 独立动态手抓取验证成功，最终抬升约 8.8 cm。
- 八组开关 ON/OFF 及目标消失保护通过。
- 现有 Inspire 完整机器人抓取在保持阶段失败（未能持续在桌面上方 8 cm
  保持三秒）。重构前后完整任务的每步关节位置与力矩逐项一致，失败阶段和
  原因也一致，确认是已有问题；没有通过放宽成功条件掩盖失败。
- wheel 从仓库外加载左右手、完整机器人、环境模板和默认抓姿成功。

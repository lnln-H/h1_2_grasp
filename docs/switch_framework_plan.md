# 开关任务在新框架中的开发约定

基线：`248dd5ed25d2e7c1b5129ed660dda39ec21beafa`（2026-11-04 读取）。先阅读 `simulation_architecture.md`、`architecture.md` 和 `student_guide.md`。

## 数据闭环

`场景 XML + Hydra → WorkbenchEnvironment → WorkbenchState → SwitchTask → TaskMotion/ArmIK → action → JointPDTracker → Newton SolverMuJoCo → 新状态`。

- `experiments/newton_switch.py` 只处理目标状态、视觉请求、状态机、成功/失败和任务指标。
- `src/h1_2_wbc/tasks/motion.py` 生成关节位置目标，IK 在私有运动学镜像上工作，不推进物理。
- `src/h1_2_wbc/envs/workbench.py` 接收动作并更新状态，执行器关节顺序不能假定等于 qpos 顺序。
- `src/h1_2_wbc/controllers/joint_pd.py` 执行目标限速、PD 与力矩限幅；重力前馈由环境更新。不要再给机器人设置 gravcomp=1。
- `src/h1_2_wbc/perception/wrist.py` 通过标定内参、手眼外参与机器人 FK 处理腕部 RGB-D，不用目标真值定位。
- XML 定义墙和开关；Hydra 定义几何路径、频率、增益、阶段时间和判据。生成 XML 和日志进入 outputs，不回写源模型。

## 与旧工作台的区别

旧版直接 MuJoCo 工作台及三目录实现保留在上层作历史参考。新开发在本目录的共享框架中完成，不将旧的 Workbench 继承结构、旧手名、相机姿态或既往 PASS 结果搬到新版。新版为官方 FTP 手，有双侧标定腕相机；真实动力学由 Newton 的原生 MuJoCo CPU 后端推进。

## 开关验收目标

1. 用固定版本依赖复现模型和环境验收。
2. 运行未修改的开关基线，记录失败阶段、腕部图像与关节状态。
3. 先定位“看不到目标、目标被遮挡、IK 未到位、接触未触发、状态未复核”中的具体环节。
4. 阶段转换应检查实际工具位姿、关节误差与速度，而不是到时间即认为到位；超时应失败并记录误差。
5. 成功必须有食指实际接触、机构状态达到目标，并在撤手后通过视觉复核；看不到目标不能继续盲按。
6. 分别运行 ON/OFF，修改位置或遮挡时单独记录结果。模型验收不能替代任务验收。

## 本机运行

在本目录运行；安装 uv 后，使用仓库锁文件同步 Python 3.12：

```bash
uv sync --frozen --python 3.12 --extra newton --extra vision --no-install-package open3d
.venv/bin/python -m experiments.verify_model
.venv/bin/python -m experiments.verify_workbench task=switch
.venv/bin/python -m experiments.newton_switch run.headless=true run.render_sensors=true run.realtime=false run.output_dir=outputs/switch_baseline
```

成功与否以本次 outputs 中的 `last_run.json` 和遥测为准。

本机安装跳过可选的 Open3D 重网格工具（其大型下载不影响本任务的 XML 导入、Newton CPU 求解或 ViewerGL）。其余运行依赖按仓库锁文件安装。

## 已实施的任务适配

- `experiments/newton_switch.py`：观察和撤手采用侧方观察位姿，避开指向面板的食指遮挡；对准后才接近，并在接近阶段检查实际位姿、关节误差和速度，超时报出诊断。
- `config/task/switch.yaml`：公开观察位置、面板局部侧移、距离、阶段超时和到位阈值；目标仍完全来自腕部 RGB-D。
- `config/controller/switch_pd.yaml`：开关专用低刚度 PD，肩肘 Kp=35/Kd=2.5、腕 Kp=14/Kd=1，保留双臂重力前馈；单独将 IK 姿态误差权重设为 0.25，以克服增量目标太小而被静摩擦阻滞的问题，不提高电机刚度。
- `config/switch.yaml`：只为开关入口选用该控制配置，保持原抓取默认控制参数。
- `experiments/diagnose_switch.py`：按秒记录实际工具点误差和相机可见像素，保存诊断图像；不向策略提供目标真值。
- `experiments/verify_switch.py`：在共享运行器中验证 ON、OFF、面板偏移和无视觉目标时不按压。

观察位姿只要求达到可见且稳定的工作姿态，手掌姿态容差较宽；接近按压区域使用更严格的姿态容差。成功条件仍要求真实食指接触、目标挡位和撤手后视觉复核，未削弱成功判据。

```bash
.venv/bin/python -m experiments.newton_switch run.headless=true run.render_sensors=true run.realtime=false run.require_success=true
.venv/bin/python -m experiments.newton_switch task.desired_on=false run.headless=true run.render_sensors=true run.realtime=false run.require_success=true
.venv/bin/python -m experiments.verify_switch
```

新版窗口由 Newton ViewerGL 提供，任务自动启动；通过 `task.desired_on=true/false` 选择目标，R 重置，O/C 张/闭手。旧版 B/N 热键不适用于新版。

## 本机图形窗口

本机为 Ubuntu Wayland。GLFW 默认选择 Wayland/EGL，而 Newton ViewerGL 使用 XWayland/GLX，混用会造成上下文错误。VS Code 启动项已在 Linux 分支指定 `PYGLFW_LIBRARY_VARIANT=x11`；未改相机标定或物理。终端图形运行使用：

```bash
PYGLFW_LIBRARY_VARIANT=x11 .venv/bin/python -m experiments.newton_switch
```

无界面传感器仍使用 EGL，不需要该图形设置。具体测试记录见 [新版开关验收](switch_validation.md)。

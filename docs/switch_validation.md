# 新框架开关验收记录（2026-11-04）

基线提交 `248dd5ed25d2e7c1b5129ed660dda39ec21beafa`，Python 3.12，仓库锁定的 Newton 1.7.0 / Warp 1.18.0，CPU 原生 MuJoCo 后端。依赖按 uv.lock 同步；本机跳过本任务不使用的可选 Open3D 重网格工具。

## 基线与修改

官方模型验收、开关基础环境验收均通过。未修改的开关任务约 7.04 秒失败：`Wrist RGB-D cannot identify a complete blue switch frame`，腕部图像可见手指遮住了面板。降低观察高度没有解决遮挡；改为侧方观察后可定位，但原来的正前方对准又丢失视觉目标。

本次仅对开关任务和配置进行适配：观察与撤手采用侧方视角；完成近距离重新定位后才接近按压；用测量位姿、关节误差和速度判断到位；失败时记录误差。保留真实食指接触、机构目标状态、撤手后视觉复核的成功判据。肩肘 PD 刚度 35，腕部 14；增量 IK 姿态权重从 0.1 调为开关专用的 0.25，避免低刚度下微小目标增量被静摩擦阻滞。没有改模型、质量、相机标定、求解器或抓取默认配置。

## 当前结果

| 测试 | 判定 | 仿真秒数 | 实际食指接触 | 视觉确认目标挡位 |
| --- | --- | --- | --- | --- |
| on | 通过 | 14.06 | True | True |
| off | 通过 | 14.48 | True | True |
| shifted_on | 通过 | 33.64 | True | True |
| no_visual_target | 通过（正确拒绝按压） | 15.04 | False | False |

面板偏移为世界坐标 `[0, 0.03, 0.02]` m，由验收脚本设置；任务不接收该真值。无视觉目标测试将蓝框变为灰色，确认任务失败且从未进入 PRESS。原始结果位于 `outputs/switch_acceptance/verification.json`，每个用例保留配置、生成场景、遥测与腕部图片。

本次未重新验证抓取成功率；抓取的模型和默认控制配置未改动。当前结果不代表任意墙面开关检测或自由站立控制已实现。

## 复现

```bash
.venv/bin/python -m experiments.verify_model
.venv/bin/python -m experiments.verify_workbench task=switch controller=switch_pd
.venv/bin/python -m experiments.verify_switch
```

## 图形运行

在本机 Wayland 会话下指定 `PYGLFW_LIBRARY_VARIANT=x11`，完整 Newton ViewerGL 开启任务也通过，约 14.06 秒仿真时间；运行日志为上层 `outputs/framework_gui_verified.log`。图形路径已检查，未出现此前混用 Wayland/EGL 与 XWayland/GLX 的上下文错误。

## 墙面位置随机化（2026-11-09）

开关默认在每次启动、每个新回合和重置时，在原位置附近均匀采样；墙面法向 X 不变，Y、Z 各为 ±0.03 m（6 × 6 cm 区域）。运行中位置固定。环境同步更新物理后端、相机渲染模型和 Newton 显示模型，完整面板不得超出墙面。

随机位置仅用于环境初始化，不传给控制任务作为定位结果。任务仍先用腕部 RGB-D 相机检测蓝色面板，定位后再对准、按压、撤手并视觉复核；检测不到时超时退出。当前使用已知蓝框外观，不代表任意外观开关识别。

配置在 `config/task/switch.yaml`：`position_region.center` 为墙面区域中心，`half_extents_yz` 为左右、上下半范围（米）；`randomize_position=false` 恢复固定位置。扩大范围还需要验证机械臂可达性和相机视野，当前固定基座不覆盖整面墙。

在 framework 目录运行：

```bash
# 图形窗口；每次启动随机位置；默认开灯
PYGLFW_LIBRARY_VARIANT=x11 .venv/bin/python -m experiments.newton_switch
# 关灯；指定种子可重现位置序列，三个回合会分别采样
.venv/bin/python -m experiments.newton_switch task.desired_on=false run.seed=1 run.episodes=3 run.headless=true run.render_sensors=true run.realtime=false
# 检查重复采样、可重现性以及物理/相机/显示位置一致性
.venv/bin/python -m experiments.verify_switch_randomization
```

随机任务验收：种子 0 的三个开灯回合、种子 1 的三个关灯回合均成功，均满足真实食指接触及视觉复核。结果分别保存于 `outputs/random_switch_on/episodes.json`、`outputs/random_switch_off/episodes.json`。原有固定位置开/关、偏移开灯、无视觉目标保护四项回归也通过；无视觉目标从未进入 PRESS。

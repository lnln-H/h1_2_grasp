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

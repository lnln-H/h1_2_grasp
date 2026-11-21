# 105 × 140 × 85 mm 纸盒仿真

使用独立配置 `paperbox_grasp`；原物块与原抓姿保持原样，站立策略权重不变。

## 摆放和夹持方向

为夹住相距 85 mm 的两侧，把纸盒放在 85 × 140 mm 的底面上，105 mm 方向竖直：

| 物体局部轴 | 全尺寸 | 用途 |
| --- | --- | --- |
| X | 0.085 m | 夹持宽度；接触面为 X=±0.0425 m |
| Y | 0.140 m | 沿四指排列方向的长度 |
| Z | 0.105 m | 竖直高度 |

纸盒中心为物体坐标原点。桌面高度仍为 0.920 m，纸盒初始中心高度调整为 0.9725 m。新配置先关闭随机摆放，使用可重复的固定位置与 yaw；夹持轴随物体转动。

如果真实纸盒以 85 mm 为竖直高度摆放，需要重新定义摆放与抓取方向，不能直接把本配置的轴顺序改掉。

## 整机仿真

```bash
cd /home/lnln/sim/newton_h1_2_scene
.venv/bin/python -m experiments.newton_grasp --config-name paperbox_grasp
```

此配置继承现有 `standing_grasp`，替换纸盒场景、视觉尺寸和右手抓姿；抬臂准备配置与胸前抬臂姿态保持一致，避免原准备姿态到上方目标的插值路径碰桌。保留原有路径和碰撞检查。
默认使用仿真物体位姿；若要启用 FoundationPose，还需要按照现有视觉部署流程启动跟踪器。

无窗口检查：

```bash
cd /home/lnln/sim/newton_h1_2_scene
.venv/bin/python -m experiments.newton_grasp --config-name paperbox_grasp \
  run.headless=true run.realtime=false run.render_sensors=false \
  run.seed=7 run.require_success=true
```

## 单独查看和编辑右手抓姿

```bash
cd /home/lnln/sim/newton_h1_2_scene
.venv/bin/python scripts/hand_grasp_editor.py --config-name paperbox_editor
```

该编辑器加载独立纸盒场景及 `grasp_poses/ftp_right_paperbox.json`，不会覆盖原有抓姿。

独立闭合、抬升测试（输出副本到 `/tmp`）：

```bash
cd /home/lnln/sim/newton_h1_2_scene
.venv/bin/python scripts/hand_grasp_editor.py --config-name paperbox_editor \
  load=grasp_poses/ftp_right_paperbox.json pose=/tmp/ftp_right_paperbox_check.json \
  headless=true grasp_test=true grasp_frames=300
```

## 物体识别模型

FoundationPose 对应模型为 `assets/foundationpose/paperbox_85x140x105.obj`，顶点单位是米，`mesh_scale=1.0`。局部轴和上表一致。`paperbox_grasp` 已将视觉配置指向该文件；尚未修改真机部署配置或运行中的识别服务。

## 已验证与限制

### 第二种纸盒抓姿（开发中）

`grasp_poses/ftp_right_paperbox_upright.json` 从物块的 `ftp_right_upright.json` 迁移，保留手的原始朝向；相对迁移结果将手沿场景 X +10 mm、Y -10 mm、Z +40 mm，手指初始目标打开 0.16 rad，闭合增量设为 0.08 rad。单手无窗口仿真中初始无手盒接触，纸盒抬升约 98.5 mm，跟随误差 3.4 mm，最终拇指、食指和中指有接触；报告手部法向力约 6.35 N。这些数值是仿真结果，不能直接视为真机接触力。

整机固定场景 seed=7 尚未通过：站立配置的增量 IK 在 SAFE_LIFT 未收敛；使用 `controller.ik.method=solve_then_interpolate` 对照后到达 CLOSE，但未形成稳定的拇指与手指对向接触。`paperbox_two_grasps` 是候选比较用的实验配置，在相同条件下选中了这个第二姿态并失败。**不要将它用于真机或当作成功的整机抓姿。**

单手复测命令（输出另存到 /tmp）：

```bash
cd /home/lnln/sim/newton_h1_2_scene
.venv/bin/python scripts/hand_grasp_editor.py --config-name paperbox_editor \
  load=grasp_poses/ftp_right_paperbox_upright.json pose=/tmp/paperbox_upright_check.json \
  task.close_delta=0.08 headless=true grasp_test=true grasp_frames=300
```

独立右手物理仿真中，初始手/盒无穿透；拇指接触 X 负面，四指接触 X 正面，确认夹持 85 mm 的两侧。闭合后抬升约 0.1002 m、保持约 0.98 s，抬升跟随误差约 0.0020 m，满足现有独立手测试成功条件。

整机无窗口测试也通过一次固定摆放试验（`run.seed=7`）：自由浮动基座、现有站立策略、仿真物体位姿输入，29.80 s 到达 `DONE`，最终纸盒抬升约 0.0837 m。选中 180° 物体对称分支与 +25° 手部 yaw 备选，预检手部路径间隙约 0.0094 m。记录见 `outputs/paperbox_grasp/last_run.json` 和 `telemetry.csv`；下次运行会更新这些文件。

纸盒目前采用刚性长方体，质量沿用原仿真的 0.1 kg，摩擦系数沿用原配置；未模拟纸板挤压变形，也未用实物测得的质量/摩擦重新标定。上述结果仅覆盖一次固定摆放，不代表随机摆放、真实相机识别或真机抓取已验证。

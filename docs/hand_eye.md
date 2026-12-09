# 右腕相机手眼标定

棋盘格：12×9 方格、11×8 内角点、格长 15 mm。目标为 RGB 光学坐标到 `right_base_link` 的变换 `T_hand_optical`。
先按[真机手册](../realworld/README.md)启动 bridge 和右腕相机；固定相机与标定板，采集期间右脚相对板不能滑动、抬起或转动。只在停稳后采样，运行中不调整系统时间。

## 终端 A：站立与示教

已有身体控制器时直接使用，不重复启动。

```bash
cd /home/lnln/sim/newton_h1_2_scene
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export UNITREE_NETWORK_INTERFACE=enp8s0
bash realworld/grasp/run.sh --execute --stand-only
```

1. `L2 + START` 请求默认姿态；人工确认双脚落地承重后，`L1 + R1 + A` 启用 STILL。
2. 托住双臂，按住 `L2 + Y` 超过 0.5 秒进入示教，调整右腕观察板的位置和朝向。
3. 松键后恢复 PD，等待停稳 1–2 秒再采样。双臂 Kp=0 时仍可能下沉，模型未准确包含相机与线缆负载。

## 终端 B：采集并自动求解

`preview=true` 打开采集窗口，`false` 关闭窗口并改用 ROS 采集服务。每次自动创建新会话，保留原始图像。

```bash
cd /home/lnln/sim/newton_h1_2_scene
source realworld/env/activate_ros2.sh
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export UNITREE_NETWORK_INTERFACE=enp8s0
source realworld/env/setup_unitree.sh
ros2 launch realworld/calibration/hand_eye.launch.py preview:=true
```

窗口内 **S 采样，Q 结束并求解**。保持完整棋盘格及少量白边入镜，每次等终端显示 `Saved` 再移动。
至少 10 张合格图，建议 25–40 张，覆盖远近、俯仰、滚转及至少两个旋转轴。
已有可视化平台时也可调用 `/hand_eye/capture`、`/hand_eye/finish`（`std_srvs/srv/Trigger`），无需另开预览。

已有正确反馈 TF 时，在 launch 命令末尾添加 `publish_fk:=false`，避免重复发布。

## 保存与应用

会话保存在 `outputs/hand_eye_real/session_*/`。
将 `result.json` 的 `hand_eye_optical.translation` 和 `quaternion_xyzw` 写入
`realworld/grasp/config.yaml` 的 `hand_eye`，四元数顺序从 xyzw 调整为 wxyz。
完成后重启抓取程序。相机或支架拆装后重新标定。

## 结束采集

在采集窗口按 Q 完成求解，再在终端 B 按 Ctrl+C 退出。
退出身体控制前先处理支撑，按[真机停止顺序](../realworld/README.md)操作。

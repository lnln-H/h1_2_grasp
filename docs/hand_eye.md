# 右腕相机手眼标定：DFvision Q12-200-15

本流程从**真机控制和右腕相机驱动已经运行**开始。相机固定在右腕，标定板固定在桌面；采集真实 RGB、相机内参和机器人反馈，求出 `T_right_base_link_optical`。板为 12×9 方格、11×8 内角点，格长 15 mm。

## 1. 开始前

- 保持 bridge、右腕相机驱动和网络连接运行；下面单独启动站立控制器与标定采集。
- 使用现有站立控制器移动右臂：可以手动示教，也可以切换预设点位。不要同时运行第二个全身命令发布器。
- 预设的 30 个点位为仿真候选，尚未验证真机碰撞、视野与稳定性；使用前须结合现场逐点及逐段审核。
- 固定相机和标定板；本流程以 URDF 的右脚 `right_ankle_roll_link` 为参考帧。采集期间**右脚相对标定板必须保持静止**，包括不能滑动、抬起或绕接触点转动；身体可以相对右脚运动，但应在每次采样时停稳。仅脚底接触地面不保证右脚坐标系不动。
- 右腕相机使用现场提供的彩色图像 `/camera/right/color/image_raw` 和对应内参 `/camera/right/color/camera_info`。
- 启动相机和采集之前，可在笔记本运行 `bash /home/lnln/sim/newton_h1_2_scene/deployment/connect_pc5.sh --sync-only`，输入 PC5 sudo 密码，将 PC5 时间对齐笔记本。此操作仅在调用脚本时执行；采集中避免调整系统时间。

## 1.1 启动站立控制

保持 bridge 运行，在笔记本新终端启动控制器：

```bash
export UNITREE_NETWORK_INTERFACE=enp8s0
bash /home/lnln/sim/newton_h1_2_scene/deployment/grasp/run.sh --execute --stand-only
```

已有控制器正在运行时不要重复启动；若刚修改过代码，按现场流程停止并重启它。遥控器按 `L2 + START` 进入默认姿态；观察实际姿态，确认双脚落地并稳定承重后，按 `L1 + R1 + A` 使能站立策略。站立策略运行、无抓取任务时，可选择下面任一种方式移动右臂。

## 1.2 两种右臂移动方式

**方式 A：手动示教（本次使用）**

1. 先托住双臂；按住 **L2**，再按住 **Y** 超过 0.5 秒，直到控制终端显示 `Teach ON`。
2. 保持按键，手动将右臂调整到观察标定板的姿态。此时双臂 Kp=0，仍有阻尼和模型重力补偿；手臂可能下沉。腰和腿保持原控制。
3. 松开任一键；终端显示 `Teach OFF` 后，控制器用最新实测双臂姿态恢复 PD 并保持。确认机器人及手臂停稳 1–2 秒，再按第 3 节采集。
4. 重复示教和采集，变化观察位置及朝向。示教不会自动保存点位或拍照。

**方式 B：预设点位**

1. 单按 **Y** 进入标定模式；进入时右臂保持当前位置。
2. 单按方向键 **上／下**选择下一个／上一个已审核点位，终端显示 `Hand-eye target Pxx`。右臂按每关节不超过 0.10 rad/s 的命令步进移动。
3. 程序不再检查到位；操作者确认右臂停止后等待 1–2 秒，再按第 3 节采集。看到 `Saved` 后再切换下一点。按 **Y** 或 **B**退出并保持。

两种方式都需要右脚相对标定板静止，并保持全板入镜。预设点位见 `config/calibration/hand_eye_waypoints_sim.json`，生成入口为 `scripts/calibration/generate_hand_eye_waypoints.py`。示教时长按组合键会清除当前预设目标。遥控或反馈过期时控制器会按现有保护处理。`L1 + 上 + A` 或 `L2 + 上 + 左` 是停止身体控制组合；停止可能撤掉身体支撑，不等于硬件急停。

双臂示教和 XR PD 增益尚未真机验证；模型未准确包含相机、支架和线缆负载。采样期间仍须托护并观察机器人。

## 2. 一条 launch 命令启动标定

保持已有 bridge、控制程序、右腕相机驱动和可视化平台运行。在笔记本打开**终端 A**，执行：

```bash
source /home/lnln/sim/newton_h1_2_scene/deployment/bridge/activate_ros2.sh
export UNITREE_NETWORK_INTERFACE=enp8s0
source /home/lnln/sim/newton_h1_2_scene/deployment/bridge/setup_unitree.sh
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
cd /home/lnln/sim/newton_h1_2_scene

ros2 launch deployment/calibration/hand_eye.launch.py output:=outputs/hand_eye_real/session_01
```

`enp8s0` 是本机已有配置；其他电脑使用其机器人网卡。launch 复用 `/lowstate`、`/camera/right/color/image_raw`、`/camera/right/color/camera_info`，自动启动右脚 `right_ankle_roll_link` 到右手 `right_base_link` 的只读 FK 和采集器；不会启动相机、bridge、查看器或运动程序。FK 使用右腿 6 个关节、腰和右臂反馈。已有正确的右脚到右手 TF 时，命令末尾加 `publish_fk:=false`，避免重复发布；若该 TF 不使用反馈接收时间，还应正确设置 `pose_time_source` 和 `tf_query_time`。不得与现有 TF 同时为 `right_base_link` 发布不同父帧。

开始时终端 A 会显示采集目录；看到 `Measured FK received` 代表收到机器人反馈。`session_01` 必须是新的空目录；省略 `output:=...` 会自动创建带时间戳的目录，绝不会覆盖已有数据。实际模型和相机参考帧须与 `right_base_link` 一致。

## 3. 通过已有可视化平台采样

使用 bridge 可视化平台的**右手彩色画面**观察标定板。新建**终端 B**，执行一次环境加载：

```bash
source /home/lnln/sim/newton_h1_2_scene/deployment/bridge/activate_ros2.sh
export UNITREE_NETWORK_INTERFACE=enp8s0
source /home/lnln/sim/newton_h1_2_scene/deployment/bridge/setup_unitree.sh
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
```

每个姿态按以下步骤执行：

1. 按第 1.2 节选择手动示教或预设点位，将右臂移到一个姿态；确认完整棋盘格及少量白边入镜，右脚和板相对静止。
2. 等待机器人和手臂停稳 1–2 秒，在**终端 B**执行：

   ```bash
   ros2 service call /hand_eye/capture std_srvs/srv/Trigger '{}'
   ```

   此命令请求采集，**成功响应不代表图片已经保存**。可按终端上方向键重新运行该命令。
3. 保持姿态，直到终端 A 出现 `Saved images/000.png, total 1`；出错则调整后重试。再移动到下一姿态。
4. 采集约 30 个姿态，包含左右倾斜、俯仰、滚转和远近变化，至少绕两个不同方向旋转。
5. 采完后在终端 B 执行：

   ```bash
   ros2 service call /hand_eye/finish std_srvs/srv/Trigger '{}'
   ```

   如果采样仍在等待，服务会拒绝结束，等该帧完成或报错后再执行一次。

launch 随后自动生成 `corners/` 标注图并求解 `result.json`，终端 A 打印结果路径后退出。至少需要 10 张合格图，建议 25–40 张。求解失败时保留原始数据与角点图，按日志排查；采集器要求使用新目录，补采应另建会话，不能直接追加到旧目录。

也可在启动命令末尾加 `preview:=true`，打开独立相机窗口：在窗口按 **S** 采样、**Q** 结束。此方式需要有图形桌面；不影响原有可视化平台。窗口和 ROS 服务任选其一，不需要安装或重启相机驱动。

`LowState` 没有与相机同步的 ROS 时间戳，本 FK 节点用本机接收反馈的时间标记 TF；现场相机时间戳与笔记本时间基准不同，launch 默认用图像到达笔记本时间查 TF。这只适用于**停稳采样**，不是硬件同步。清单保存相机原始时间、接收时间和 TF 查询时间。

## 4. 查看结果

查看终端 A 的 `Worst held-out closure`，它是留出图片的最大位置和角度闭合误差（mm、度）；是否满足要求取决于抓取公差。打开 `outputs/hand_eye_real/session_01/corners/` 的标注图：绿点应落在交点，0 号应对应实物上的同一角点。结果文件 `result.json` 的主要字段：

- `T_hand_optical`：RGB 光学坐标到 `right_base_link` 的变换。
- `hand_eye_optical`：相同结果的平移（米）和四元数 `xyzw`；`optical_frame` 是图像光学帧。
- `validation`、`reprojection_rms_px` 和 `rejected_frames`：求解质量和被拒绝帧。

无法检测时先调整图案完整度、清晰度和反光；提示旋转不足时采集更多不同轴的旋转；TF 查询失败时核对帧名、状态和时间基准。

## 5. 独立复测

保持相机安装、板和右脚位置不变，重新执行第 2 节 launch 命令，将 `output:=` 改为 `outputs/hand_eye_real/session_02`，按第 3 节采集一组新的不同姿态并结束。然后在笔记本新终端运行：

```bash
cd /home/lnln/sim/newton_h1_2_scene
uv run --extra vision python - <<'PY'
import json
from pathlib import Path

import cv2
import numpy as np

from h1_2_wbc.perception.hand_eye import board_from_dataset, observe_board, pose_errors, validate_transform

result = json.loads(Path("outputs/hand_eye_real/session_01/result.json").read_text())
path = Path("outputs/hand_eye_real/session_02/dataset.json")
dataset = json.loads(path.read_text())
board = board_from_dataset(dataset)
intrinsics = np.asarray(dataset["camera_matrix"], dtype=float)
distortion = np.asarray(dataset["dist_coeffs"], dtype=float)
hand_optical = np.asarray(result["T_hand_optical"])
reference = np.asarray(result["T_base_target_from_training"])

for frame in dataset["frames"]:
    image = cv2.imread(str(path.parent / frame["image"]), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError(f"读取图片失败 {frame['image']}")
    observation = observe_board(image, board, intrinsics, distortion)
    if observation is None or observation[1] > 1.5:
        print(frame["image"], "图像未通过筛选")
        continue
    hand = validate_transform(frame["T_base_hand"])
    recovered = hand @ hand_optical @ observation[0]
    print(frame["image"], pose_errors(recovered, reference))
PY
```

输出是新图恢复的板位姿与第一组训练参考的偏差。留出帧和新姿态都应满足任务公差；再用已知点进行实际工作距离的独立测量。板若已移动，不能直接与第一组参考比较。

## 6. 将结果用于真机抓取

`session_01` 的结果已填入 `/home/lnln/sim/newton_h1_2_scene/deployment/grasp/config.yaml`：

```yaml
hand_eye:
  reference_body: right_base_link
  camera_frame: right_color_optical_frame
  translation: [-0.06648635182082098, 0.05415479946742142, -0.019428904356160855]
  quaternion_wxyz: [0.720771444213905, -0.11813794027350467, 0.15494742900387665, -0.6652242077065627]
```

`quaternion_wxyz` 来自 `hand_eye_optical.quaternion_xyzw`，将 `[x, y, z, w]` 调整为 `[w, x, y, z]`；不是 `hand_eye_mujoco`。结果方向为 `T_hand_optical`，使用时 `T_base_object = T_base_hand @ T_hand_optical @ T_optical_object`。该结果尚未独立复测，留出帧最大闭合误差为 7.68 mm、0.46°；首次抓取在可靠支撑、低速、可立即停止的条件下验证。相机或支架拆装后重新标定。

## 可选：仿真练习

首次想先熟悉流程时，可在笔记本离线执行，不需要 ROS 或相机：

```bash
cd /home/lnln/sim/newton_h1_2_scene
uv run --extra vision python -m scripts.calibration.hand_eye simulate \
  --samples 30 --seed 7 --output outputs/hand_eye_q12_preflight
```

正常可见 `30 accepted frames, 6 held out, 0 rejected`。仿真只检查离线流程；仿真外参不能用于真实相机。

## 标定工具分工与独立命令

所有命令从项目根目录执行。算法与棋盘格几何统一由
`src/h1_2_wbc/perception/hand_eye.py` 提供。

| 模块 | 用途 |
| --- | --- |
| `deployment.calibration.record_hand_eye` | 真机静止姿态下采集图像、CameraInfo 和机器人 TF。 |
| `deployment.calibration.hand_eye_robot_tf` | 读取 LowState，发布基座到手的 FK/TF，不发运动命令。 |
| `scripts.calibration.hand_eye` | 仿真生成数据、角点查看及离线外参求解。 |
| `scripts.calibration.calibrate_hand_eye` | 校验仿真 XML 相机安装外参与配置的一致性。 |
| `scripts.calibration.generate_hand_eye_waypoints` | 模型中生成候选标定点并检查视野、采样碰撞。 |

```bash
python -m deployment.calibration.record_hand_eye --help
python -m deployment.calibration.hand_eye_robot_tf --help
python -m scripts.calibration.hand_eye inspect outputs/hand_eye_real/session_01/dataset.json --output outputs/hand_eye_real/session_01/corners
python -m scripts.calibration.hand_eye solve outputs/hand_eye_real/session_01/dataset.json --result outputs/hand_eye_real/session_01/result.json
python -m scripts.calibration.calibrate_hand_eye run.headless=true
python -m scripts.calibration.generate_hand_eye_waypoints --output outputs/calibration/waypoints.json
```

候选标定点不会自动下发到真机；模型视野和采样碰撞结果不代替实际路径验证。

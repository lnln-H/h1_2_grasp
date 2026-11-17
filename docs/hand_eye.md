# H1-2 右腕相机手眼标定

本流程采用 **眼在手上（eye-in-hand）**。相机刚性安装在右腕，ArUco 板固定在基座参考系中。程序使用同一时刻的机器人正运动学位姿和标定板图像，求解相机光学坐标系在手坐标系下的位姿。

## 1. 运行仿真

从仓库根目录运行。已有装好 vision 依赖的 `.venv` 时，可将 `uv run --extra vision python` 换成 `.venv/bin/python`。

```bash
uv run --extra vision python -m experiments.hand_eye simulate
```

仿真借用当前 H1-2 MuJoCo 模型计算右臂 FK，基座保持初始位姿，在关节限位内采样，用针孔模型将固定标定板投影为相机图片。相机的安装真值用于合成图像和最后计算误差。求解器使用图像中检测到的角点和手部 FK。仿真可无窗口运行，覆盖成像和标定算法，省略三维场景遮挡、接触动力学和相机驱动。

| 产物（默认位于 `outputs/hand_eye/`） | 用途 |
| --- | --- |
| `board.png` | 可打印的 4×3 ArUco 板，字典 `DICT_4X4_50`，ID 0–11。 |
| `images/*.png` | 合成腕部图像，可直接打开检查。 |
| `dataset.json` | 内参、板尺寸和逐帧图像路径及机器人位姿，可作为实机数据格式模板。 |
| `result.json` | 外参、训练与验证图像、逐帧重投影误差、剔除原因和仿真真值误差。 |

下面两条命令分别检查采集后回放，以及角点加入额外高斯噪声后的误差。

```bash
uv run --extra vision python -m experiments.hand_eye solve outputs/hand_eye/dataset.json \
  --result outputs/hand_eye/replay.json

uv run --extra vision python -m experiments.hand_eye simulate \
  --samples 30 --seed 7 --noise-px 0.35 --output outputs/hand_eye_noise
```

本机默认种子 7 的实测结果，OpenCV 5.0.0。不同版本的角点细化可能使结果略有变化。

| 实验 | 用于求解 / 留出验证 | 外参相对真值误差 | 留出帧最大闭合误差 |
| --- | --- | --- | --- |
| 默认，无额外角点噪声 | 24 / 6 | 2.58 mm / 0.475° | 5.29 mm / 1.293° |
| 额外角点噪声标准差 0.35 px | 24 / 6 | 9.81 mm / 2.574° | 12.44 mm / 2.337° |

## 2. 准备并采集实机数据

1. 将打印好的板粘在平整的硬板上并固定。打印时锁定纵横比，用尺确认黑色标记外边长为 30 mm，相邻黑边间距为 8 mm。黑色阵列整体为 144 × 106 mm。若打印件等比例缩放，在 JSON 中填实测的标记边长和间距，单位用米。
2. 准备当前 RGB 流的相机内参和畸变系数。原始图像填原始 `K` 和 OpenCV 顺序的畸变系数。已经去畸变的针孔图像填矫正后的内参和零畸变。图片的实际分辨率要与内参匹配。
3. 固定机器人基座，固定标定板和相机安装。移动右臂到不同位置和姿态，停稳后记录 RGB 图像和对应曝光时刻的 `T_base_hand`。建议采 25–40 帧，绕至少两个不同方向转动腕部，并改变距离和图像中的板位置。尽量让板完整、清晰地出现在画面内。示例中的随机仿真姿态直接写入模型关节，实机使用现场的示教和限位流程。
4. 用实机关节反馈做 FK，或从 TF 读取手在基座下的变换。ROS 2 中使用 `lookup_transform(base_frame, hand_frame, image_stamp)`，将返回的旋转和平移填入 4×4 矩阵。将取图和取位姿关联到同一时间戳。实机所选手坐标系应与部署外参时使用的坐标系一致。
5. 按仿真 `dataset.json` 的格式把相机参数、板尺寸和图像/位姿对写入实机清单。下方只展示一条样本的格式，内参和矩阵是示例值。脚本需要至少 10 个通过检测和筛选的样本。

```json
{
  "hand_frame": "right_base_link",
  "image_size": [640, 480],
  "camera_matrix": [[433, 0, 319.5], [0, 433, 239.5], [0, 0, 1]],
  "dist_coeffs": [0, 0, 0, 0, 0],
  "marker_length_m": 0.030,
  "marker_gap_m": 0.008,
  "frames": [
    {
      "image": "images/000.png",
      "T_base_hand": [[1, 0, 0, 0.30], [0, 1, 0, -0.20], [0, 0, 1, 0.95], [0, 0, 0, 1]]
    }
  ]
}
```

`image_size` 的顺序是宽、高，图像路径相对于清单所在目录。每帧使用同一个基座坐标系，平移单位统一为米。相机节点和机器人节点负责记录图像与位姿，求解命令离线读取文件。

```bash
uv run --extra vision python -m experiments.hand_eye solve /path/to/dataset.json \
  --result outputs/hand_eye/real_result.json
```

## 3. 查看结果并部署

约定 `T_A_B` 将 B 坐标系中的点变换到 A。每帧满足：

```text
T_base_target = T_base_hand @ T_hand_optical @ T_optical_target
```

`T_optical_target` 来自 ArUco 角点与已知平面坐标的 PnP，`T_hand_optical` 用 Park–Martin 的 `AX = XB` 求解。 [OpenCV PnP 文档](https://docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html) · [Park–Martin 论文](https://doi.org/10.1109/70.326576)

- `reprojection_rms_px` 衡量每张图的角点拟合质量。程序要求识别至少 3 个板上标记，默认过滤 RMS 大于 1.5 px 的图像。图像大量被剔除时，检查运动模糊、反光、板尺寸和内参。
- `validation` 使用每五张合格图中的第一张作留出验证。每条误差将该帧恢复的板位姿与训练帧恢复的平均板位姿比较，单位为 mm 和度。重投影误差小但闭合误差大时，优先核对图像与 FK 的时间戳、矩阵方向、相机安装刚性和基座是否移动。姿态不足时，补采不同轴向的腕部转动。
- 实机没有仿真真值。应按任务公差检查留出帧及独立复测中的目标位置和姿态，再决定是否部署。

部署到 ROS 相机光学帧时，使用 `T_hand_optical`。OpenCV 光学帧采用 X 右、Y 下、Z 向前。发布静态 TF 时以选定的手部帧为父帧，以实际 RGB 光学帧为子帧，直接使用 `hand_eye_optical` 提供的平移和 `quaternion_xyzw`。

如果应用使用本仓库腕部感知的 MuJoCo 相机轴约定，把结果中 `hand_eye_mujoco` 的字段复制到 `config/perception/rgbd.yaml` 的 `hand_eye` 下。它通过右乘 `diag(1, -1, -1, 1)` 将光学坐标系转换成 MuJoCo 相机约定，四元数顺序为 `w, x, y, z`。在通过本仓库的 FoundationPose 桥接使用真实相机与 FK 时，还需将 `perception.pose_tracker.use_mujoco_camera_pose` 设为 `false`。

原入口 `experiments.calibrate_hand_eye` 继续用来核对模型 XML 和仓库现有外参配置。完整的图像标定和实机数据回放使用 `experiments.hand_eye`。

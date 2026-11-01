# Inspire FTP Hand 抓姿调试

只使用官方 H1-2 URDF 中的 Inspire FTP Hand。左右手、独立工具和整机共用
`assets/h1_2/left_hand.xml` 与 `right_hand.xml`。

## 启动与交互

```bash
uv sync --python 3.12 --extra newton
uv run python scripts/hand_grasp_editor.py
uv run python scripts/hand_grasp_editor.py hand=left
```

编辑器使用 Newton ViewerGL，在 macOS、Linux 和 Windows 均使用普通 Python。
暂停时左键拖动手掌平移，Shift+左键旋转；拖动指节用耦合点 IK。
中键拖动旋转相机，Shift+中键平移，滚轮缩放；左侧面板的 Example Options 中提供
手掌位姿、六个主动关节滑块以及保存、加载和张闭手按钮。空格或 Pause 控制仿真。

在 ViewerGL 的 **Visualization → Show Contacts** 打开接触显示，也可在启动时设置
`show_contacts=true`。黄色点表示 MuJoCo 接触位置，绿色箭头表示法向，红色箭头
表示作用在第一个碰撞几何上的接触力；无有效约束力时没有红色箭头。`Contact Mode`
只控制黄色点，不对粘着或滑动分类。暂停调姿时显示当前前向计算的接触，运行时
显示物理模拟的接触。

## 主动关节与 mimic

每手 12 个物理关节、6 个主动通道，前缀为 `left_` 或 `right_`：

| 主动关节 | 范围 rad | 作用 |
| --- | --- | --- |
| `thumb_1_joint` | 0–1.1641 | 拇指旋转 |
| `thumb_2_joint` | 0–0.5864 | 拇指屈曲 |
| `index_1_joint`、`middle_1_joint`、`ring_1_joint`、`little_1_joint` | 0–1.4381 | 四指屈曲 |

四指第二关节为第一关节的 1.0843 倍；拇指第三关节为第二关节的 0.8024 倍，
第四关节为第三关节的 0.9487 倍。原始从动限位完整保留。物理用 native equality；
暂停时显式同步从动角，拖动 IK 的雅可比包含传动链。

## 物理抓取与暂停恢复

编辑场景包含独立动态手、地面和 **10×5×5 cm、0.1 kg** 物块。手根是官方
`left_base_link` / `right_base_link` 的局部原点；动态腕部通过 weld 跟踪 mocap。
运行时只移动目标，不直接改写动态手和物块位姿。
重力为 `[0,0,-9.81]`，手和物块均不使用重力补偿；腕部由 weld 支撑和带动。

空格记录当前状态，屈曲主动目标向内增加 0.1 rad 并裁剪到限位，拇指
`thumb_1_joint` 目标保持不变。闭合 1.5 秒，两秒 smoothstep 上移 10 cm，再保持一秒。
角度目标独立于电机 ctrl，PD Kp=10、Kd=0.05，受官方 **±10 N·m** 限幅。
物理 500 Hz、PD 控制 50 Hz、ViewerGL 目标显示频率为 50 Hz，界面随显示器 DPI 缩放；渲染负载较高时实际帧率可能下降。

成功要求最终持续至少 0.5 秒满足：物块抬升 5 cm、相对跟随误差小于 3 cm、
有手部承载接触且没有地面支撑。再次暂停恢复准备好的手、关节和物块，速度及时间
归零；重复运行不累加闭合量。

## 姿态文件

默认 `grasp_poses/ftp_right.json` / `ftp_left.json`；S 保存、L 加载、R 重置。
运行前及关闭窗口时自动保存；运行中保存准备好的姿态，不保存抬升瞬间。

```bash
uv run python scripts/hand_grasp_editor.py pose=grasp_poses/my_ftp.json
uv run python scripts/hand_grasp_editor.py headless=true grasp_test=true load=grasp_poses/my_ftp.json pose=/tmp/replay.json
```

v3 格式记录 `model=unitree_h1_2_inspire_ftp`、side、米/弧度、wxyz 四元数、实际手根
和物块位姿、六个主动角、十二个实测角及结果。旧普通 Inspire 的 v1/v2 和 `R_/L_`
抓姿不能直接作为 FTP 抓姿，程序明确拒绝；个人旧文件不被覆盖。

## 与整机实验的姿态格式

独立手编辑器是唯一调姿入口，使用上述 v3 格式。包内历史示教采用相对物体的
`wrist_in_object/finger_targets` 格式，其中 wrist_body 指
`right_palm_force_sensor`，不等同于腕关节 frame。新整机实验默认通过 RGB-D 定位
物块，不加载该历史示教，也不能直接加载编辑器的 v3 文件。

启动选项、频率和控制参数使用 [Hydra 配置](../config/README.md)，可以通过
`--cfg job --resolve` 查看。编辑器的物理模拟使用原生 MuJoCo，显示使用 Newton
ViewerGL；整机 grasp/switch 使用 Newton 的 MuJoCo CPU 后端和相同的 ViewerGL。

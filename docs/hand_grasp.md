# Inspire FTP Hand 抓姿调试

只使用官方 H1-2 URDF 中的 Inspire FTP Hand。左右手、独立工具和整机共用
`assets/h1_2/left_hand.xml` 与 `right_hand.xml`。

## 启动与交互

```bash
uv sync --python 3.12
uv run python scripts/hand_grasp_editor.py
uv run python scripts/hand_grasp_editor.py --hand left
```

GLFW 编辑器在 macOS 也使用普通 Python。左键拖动手掌平移，Shift+左键旋转；
拖动指节用耦合点 IK。右键/中键和滚轮控制相机，滑块调整手掌及六个主动角。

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

空格记录当前状态，屈曲主动目标向内增加 0.1 rad 并裁剪到限位，拇指
`thumb_1_joint` 目标保持不变。闭合 1.5 秒，两秒 smoothstep 上移 10 cm，再保持一秒。
角度目标独立于电机 ctrl，PD Kp=10、Kd=0.05，受官方 **±10 N·m** 限幅。
物理 500 Hz、GLFW 显示 50 Hz，字体适应显示器缩放。

成功要求最终持续至少 0.5 秒满足：物块抬升 5 cm、相对跟随误差小于 3 cm、
有手部承载接触且没有地面支撑。再次暂停恢复准备好的手、关节和物块，速度及时间
归零；重复运行不累加闭合量。

## 姿态文件

默认 `grasp_poses/ftp_right.json` / `ftp_left.json`；S 保存、L 加载、R 重置。
运行前及关闭窗口时自动保存；运行中保存准备好的姿态，不保存抬升瞬间。

```bash
uv run python scripts/hand_grasp_editor.py --pose grasp_poses/my_ftp.json
uv run python scripts/hand_grasp_editor.py --headless --grasp-test --load grasp_poses/my_ftp.json --pose /tmp/replay.json
```

v3 格式记录 `model=unitree_h1_2_inspire_ftp`、side、米/弧度、wxyz 四元数、实际手根
和物块位姿、六个主动角、十二个实测角及结果。旧普通 Inspire 的 v1/v2 和 `R_/L_`
抓姿不能直接作为 FTP 抓姿，程序明确拒绝；个人旧文件不被覆盖。

## 其他调试脚本

- `mujoco_pose_tuner.py`：Tk 调姿，保存 `freejoints/joints`，仅显示主动关节并同步 mimic。
- `mujoco_grasp_pose_viewer.py`：整机 6D IK 示教预览。
- `mujoco_mocap_grasp.py`：同一右手的动态诊断，±10 N·m 限幅；保留示教物块
  **7.5×16×7 cm**，与编辑器的小物块不同。

独立手旧 freejoint 在腕部安装 frame，现在位于真正的手掌根。包内样例已转换，
保持同一几何姿态；外部旧 FTP freejoint 文件需要先转换。Newton 的
`wrist_in_object/finger_targets` 是另一种格式，其中 wrist_body 实际指
`right_palm_force_sensor`，不等同于腕关节 frame。

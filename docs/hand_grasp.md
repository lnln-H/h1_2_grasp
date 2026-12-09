# 手部抓姿调试

先调 migrated，再关闭窗口调 upright；无需 bridge 或 FoundationPose。`show_contacts=true` 显示接触，`false` 隐藏。

## 启动编辑器

`POSE` 选择要调整的文件，保存会更新该文件；需要副本时将 `pose=` 改为新路径。

```bash
cd /home/lnln/sim/newton_h1_2_scene
source scripts/activate_newton_ros.sh
POSE=grasp_poses/ftp_right_paperbox_migrated.json
# 第二组改为：POSE=grasp_poses/ftp_right_paperbox_upright.json
python scripts/hand_grasp_editor.py --config-name paperbox_editor \
  "load=$POSE" "pose=$POSE" show_contacts=true
```

| 操作 | 功能 |
| --- | --- |
| 暂停时左键拖手掌 / Shift＋左键 | 平移 / 旋转 |
| 拖动指节 / 左侧 Example Options | 指节 IK / 位姿与六个主动关节滑块 |
| 空格 | 执行闭合、抬升、保持；再次暂停恢复准备姿态 |
| S / L / R | 保存 / 加载 / 重置；开始测试前和退出窗口时也会保存 |
| 中键 / Shift＋中键 / 滚轮 | 相机旋转 / 平移 / 缩放 |

按 Esc 关闭窗口，再启动另一组抓姿。窗口关闭时也会保存到 `pose=` 指定的文件。

需要在整机中单独使用某个模板，在[仿真启动命令](simulation.md)中添加
`task.grasp_pose=grasp_poses/ftp_right_paperbox_migrated.json`。

第二组改用 `grasp_poses/ftp_right_paperbox_upright.json`。

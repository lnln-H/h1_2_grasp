# 纸盒抓取启动

真机的位姿、手型、时长和 IK 参数位于所选 [任务目录](../realworld/grasp/tasks/README.md)。仿真独立使用原有 profile，不加载真机任务覆盖；两端共用任务和 IK。

## 选择入口

| 需求 | 入口 |
| --- | --- |
| 新 IK＋FoundationPose 抓取及成功率 | `paperbox_upper_body_foundationpose`，按[仿真运行](simulation.md)启动 |
| 带下肢策略的纸盒站立仿真 | `paperbox_grasp` |
| 普通 / 立腕抓姿编辑 | [手部调姿](hand_grasp.md) |
| 真实相机和抓取 | [真机运行](../realworld/README.md) |

站立仿真单终端启动：

```bash
cd /home/lnln/sim/newton_h1_2_scene
source scripts/activate_newton_ros.sh
python -m experiments.newton_grasp --config-name paperbox_grasp
```

默认自动选择两个纸盒抓姿。要指定单个抓姿，在命令末尾添加
`task.grasp_pose=grasp_poses/ftp_right_paperbox_migrated.json`；
第二组使用 `grasp_poses/ftp_right_paperbox_upright.json`。

仿真使用 UpperBodyIK，先求解并选定最终抓姿，再确定 ABOVE_OBJECT；不使用额外位置补偿。抓取 X 退让、预抓取 X 退让、面法线推进及高度修正均为 0，两组模板的 `world_position_offset_m` 均为 `[0,0,0]`。最终目标直接由纸盒位姿和保存抓姿计算，预抓取仅保留常规垂直抬高。

真机任务可以有自己的位置补偿，具体值及示教覆盖以所选任务配置为准，不影响仿真。

窗口中空格暂停、Esc 关闭；终端运行可用 Ctrl+C 结束。

# 物体资源

每个 `<id>.yaml` 是该物体尺寸、质量、摩擦和颜色的唯一来源。`size_m` 为局部 XYZ 完整尺寸（米），原点在几何中心；当前均为 `shape: box`。

| ID | 用途 |
| --- | --- |
| `grasp_block` | 默认抓取物块 |
| `grasp_block_50`、`grasp_block_60` | 不同高度的位姿对照 |
| `paperbox` | 真机纸盒与纸盒仿真 |
| `paperbox_100` | 独立上半身 IK 演示 |

仿真用 `object_asset=<id>` 选择，真机在 `realworld/grasp/config.yaml` 设置；跟踪标签 `object_id: block` 不表示尺寸。
识别 OBJ 自动生成到 `outputs/object_meshes/`，无需维护另一份模型；查询路径用 `python -m h1_2_wbc.objects paperbox --field mesh_path`。

构建器统一应用尺寸、质量、摩擦、颜色和桌面高度；编辑器、识别与真机共用定义。质量和摩擦为仿真基线，未经实物测量。
抓姿 JSON 是制作时的快照；尺寸变化后必须重新调姿，不能自动适配。缓存和历史输出不作为主配置。
打包时 YAML 原样放入 `h1_2_wbc/assets/objects/`，生成文件仍写工作目录 `outputs/`。

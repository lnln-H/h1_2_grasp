# H1-2＋Inspire FTP 模型

官方原始 URDF 固定提交 `c0b722ba32084e2d75305014fdcc33b1d907ec4a`；`source.json` 保存校验和及 88 个网格哈希，原始 URDF 不改写。

| 文件 | 内容 |
| --- | --- |
| `body.xml` | 身体/双臂 27 主动关节、浮动根、双手挂接及腕部支架 |
| `left_hand.xml`、`right_hand.xml` | 每手六主动/六从动关节、六个 native equality，手根为各自 base_link |
| `defaults.xml` | 明确命名的关节、接触、显示及 mimic 默认类 |
| `scene.xml` | 环境模板与 robot_mount |

`robot_spec()` 用 MjSpec 挂接双手，`load_robot()` 编译；`robot_xml_path()` 将装配缓存导出到 `outputs/models/h1_2.xml`，不在 assets 再留扁平副本。

## 模型假设

| 类 | damping | armature | frictionloss |
| --- | --- | --- | --- |
| robot_joint | 1 | 0.1 | 0.2 |
| hand_joint | 0.1 | 0.01 | 0 |

躯干碰撞盒半宽 `[0.12,0.16,0.28]` m、中心 `[0,0,0.25]`；惯量不受该简化影响。
运行 XML 每手总质量 0.790 kg，掌根 0.53436 kg，掌惯量同比缩放；质心及附加载荷并非准确实测。
物理运行参数以选定 profile 为准，官方力矩限位保留。完整来源和修正假设见[资产来源](../ASSET_SOURCE.md)。

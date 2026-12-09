# 模型与策略来源

## 机器人和手

来源：[unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros)，文件 `robots/h1_2_description/h1_2_with_FTP_hand.urdf`，固定提交 `c0b722ba32084e2d75305014fdcc33b1d907ec4a`。
本地原始 URDF 字节不变；88 个网格哈希在 `h1_2/source.json`，来源及许可证随资产保留。
装配保留 92 个 link、51 个转动关节、12 个 mimic、位置/力矩限位及轴；速度限位作为 metadata。躯干碰撞简化为盒子，不改惯量。
双腕 D345I 支架为项目附件，左支架为镜像；相机挂于手根 `base_link`，相机帧本身不增加碰撞几何。

## 手部质量修正

原 URDF 每手合计 3.2783 kg；运行 XML 按 [Inspire 规格](https://www.inspire-robots.com/dexterous%20hands/rh56dftp-series/)采用每手 0.790 kg（原产品规格 790±10 g，页面名称曾更新）。
保留手指/传感器 0.25564 kg，掌根由 3.02266 改为 0.53436 kg，掌惯量按相同比例缩放；质心为模型估计，不是厂家实测值。
整机修正后总质量 74.5640 kg，不含额外场景负载；相机/支架/线缆没有单独准确质量。
原 URDF 只作来源参考；仿真使用修正 XML。关节力矩限位沿用 URDF，手主动关节为 ±10 Nm。

## 下肢策略

`standing/policy_model_15919.onnx` 为 `/home/lnln/sim/h1_2_policy_15919_nominal/policy_model_15919.onnx` 原样副本，来自 `2026-12-01_18-10-11_walking_v2_domain_workspace_extra500m` 的 `model_15919.pt`。
SHA256：`97382ed091476b1f03942b44159c118f4295c01c3009d902cf8da6dc146d7315`。
绑定配置和元数据在 `standing/policy_model_15919.yaml`、`metadata.json`；接口见[策略说明](standing/README.md)。

## 任务物体

主配置在根目录[assets/objects](../../../assets/objects/README.md)，为仿真基线长方体，不是实测 CAD；识别 OBJ 由尺寸生成到 `outputs/`。
装配导出和安装包副本不作为第二套可编辑模型来源。

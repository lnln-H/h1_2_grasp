# H1-2 model_8287_nominal 下半身策略

来源为 /home/lnln/sim/h1_2_policy_8287_nominal，导出自
2026-11-17_23-13-53_walking_v2_resume_stage1_500m_stage2_500m 的 model_8287。
policy.onnx 是原 policy_model_8287.onnx 的原样副本，绑定配置见
policy_model_8287.yaml，完整关节顺序和默认角度见 metadata.json。
权重 SHA256：`a97387273a78888e6716444cc782490b2aeebb89a738fd5c3ed8ad74685392e4`。
当前权重由 `model_8287.pt` 导出。

适配器为 src/h1_2_wbc/controllers/lower_body_policy.py，控制周期 0.02 s。
输入 obs 为 float32 [1,339]，输出 actions 为 [1,12]。模型内含观测归一化。

| 观测范围 | 内容 |
| --- | --- |
| 0:30 | torso IMU 局部角速度，10 帧 |
| 30:60 | torso IMU 局部单位重力，10 帧 |
| 60:180 | 腿角减模型默认腿角，10 帧 |
| 180:300 | 腿速度乘 0.05，10 帧 |
| 300:310 | 腰角，10 帧 |
| 310:320 | 腰速度乘 0.05，10 帧 |
| 320:323 | 身体系速度指令 |
| 323:324 | 运动模式，指令平移模长加转向绝对值 >= 0.01 时为 1 |
| 324:336 | 上一控制步原始动作 |
| 336:337 | 上半身目标跟踪开启信号 |
| 337:339 | 0.6 s 周期的 sin/cos，相位计时在站立时继续，站立输出为零 |

历史按项从旧到新排列。重置清空历史、上一动作和相位时钟。
左右腿默认角均为 [0,-0.4,0,0.7,-0.45,0] rad，依次为髋 yaw、pitch、roll、
膝、踝 pitch、roll。初始化、相对腿角观测和动作偏置统一读取 ONNX 元数据。
目标腿角为默认角度加 0.25 倍原始动作，再按 90% 软限位裁剪。
只控制 12 个腿关节，PD 使用模型元数据。IMU 来自 torso 的 imu site。
运行时根据任务的手臂笛卡尔或关节目标是否开启生成 reaching_active。
旧 accelerometer 参数保留供控制器接口兼容，339 维模型不使用该项。

使用 config/standing_grasp.yaml 启用，固定下半身配置不调用该策略。
当前配置默认关闭自动调整站位，腿策略接收零速度指令。
运行和验证范围见 [日常运行手册](../../../../docs/run_standing_grasp.txt)。

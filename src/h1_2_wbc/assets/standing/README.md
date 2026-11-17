# H1_2 下肢策略（站立与走动模式）

权重来自 `h1_2_lower_body_mode/policy.onnx`。Newton 适配器位于 `h1_2_wbc.controllers.lower_body_policy`。
模型：2026-11-13_23-40-25_walking_mode_obs_30000/model_29999.pt 对应导出的 policy.onnx。
模型使用包含站立/走动标志的 354 维观测。视觉抓取调整站位后，Newton 根据骨盆位置误差和速度发送有界速度指令，其余阶段发送零速度指令。

## 接入

适配器使用 NumPy 和 ONNX Runtime，也支持 ONNX 参考后端。
已有全身控制框架提供传感器数据、关节映射、指令发送和上半身控制。

```python
from h1_2_wbc.controllers.lower_body_policy import LowerBodyPolicy
policy = LowerBodyPolicy()
# 进入/重新进入策略控制时调用 policy.reset()
# 每 0.02 s 调用一次。q、dq 均按 policy.joint_names 顺序排列。
leg_target = policy.step(q, dq, imu_quat_wxyz, imu_gyro,
                         imu_accelerometer, command=[vx, vy, yaw_rate])
# 只将 leg_target 写入 policy.action_joint_names 对应的 12 个腿部目标。
# PD 增益使用 policy.kp / policy.kd；上半身目标保留全身控制器结果。
```

q 为 rad，dq 和 gyro 为 rad/s；accelerometer 为 IMU 原始加速度计读数 m/s²，
保留其重力响应，不传入去重力后的世界系线加速度。
gyro/accelerometer 必须在训练 torso IMU site 的局部坐标中。
四元数顺序 wxyz，表示同一 IMU 坐标系在世界坐标中的姿态，世界 z 轴向上。
若硬件坐标不同，调用前完成转换。
command 是身体坐标系前向 vx、左向 vy（m/s）、正向绕 z 的 yaw_rate（rad/s）。
本轮训练初期范围：vx [-0.5,1]，vy ±0.5，yaw_rate ±1；5000轮后 vx [-1,2]，vy ±1。训练转向为 heading 控制。范围不等于已经验证的部署能力。
适配器不对命令进行限幅，由全身控制框架负责。

## 模型接口

float32 输入 obs [1,354]，输出 actions [1,12]。
输入按观测项分块，每块历史从旧到新；不能先拼单帧再按帧堆叠。

| 偏移（半开区间） | 内容 | 缩放 |
|---|---|---|
| 0:30 | IMU 角速度，10×3 | 1 |
| 30:60 | IMU 加速度，10×3 | 0.1 |
| 60:90 | IMU 系重力方向，10×3 | 单位向量 |
| 90:210 | 双腿相对默认角度，10×12 | 1 |
| 210:330 | 双腿关节速度，10×12 | 0.05 |
| 330:340 | 腰部绝对角度，10×1 | 1 |
| 340:350 | 腰部速度，10×1 | 0.05 |
| 350:353 | 当前 vx,vy,yaw_rate | 1，无历史 |
| 353:354 | locomotion_mode：站立0、走动1 | 1，无历史 |

第一次调用用当前值填满 10 帧历史。模型包含观测归一化，不要重复归一化。
不输入上一动作、步态相位或双手目标。腿部顺序见适配器 action_joint_names。
动作转换：目标角度 = 默认腿部角度 + 0.25 × action，然后按适配器软限位裁剪。
不对原始动作进行 ±1 裁剪，与现有 walking 部署保持一致。

默认腿部角度（左腿后右腿）：
[0,-0.40,0,0.70,-0.45,0, 0,-0.40,0,0.70,-0.45,0]。
此固定默认值沿用现有部署 YAML，覆盖 ONNX 元数据中采样出的随机默认姿态。
腰部相对位置不减默认值；现有验证时腰部独立保持在 0 rad。

## 全身控制边界

策略仅输出 12 个腿部位置目标，不输出力矩、不控制腰部和双臂。
腰部和双臂的控制、重力补偿、负载建模由队友的全身控制框架负责。
不包含真机桥接或急停实现。站立抬脚 termination/reset 是训练规则，不在 ONNX 内，
实机异常退出不能直接等同于仿真 reset。

## 新增二值观测

`norm(command[:2]) + abs(command[2]) <= 0.1` 时 mode=0，否则 mode=1。
使用当前速度指令，不使用实际速度；不需要等待1秒停步过渡期。
旧的350维历史和3维速度指令排列不变，只在输入最后追加一个float32。
纯前进指令0.1 m/s仍判为站立，本包忠实保留训练规则，没有修改阈值。
当前训练使用1秒停步过渡、任一脚连续离地超过0.5秒终止，终止权重-300。
这些训练规则不在ONNX推理图内。

模型 SHA256：`ed2f8bb67079397997eef68d9511e4ca543330548e76a4961336f8b33c0adfd1`
已核对导出模型的9个参数张量与 model_29999.pt 一致。

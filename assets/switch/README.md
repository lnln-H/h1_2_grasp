# 墙面开关资产

`wall_switch.xml` 是开关尺寸和颜色的 MuJoCo 参考模型。当前 Newton 场景直接在 `wall_switch_env.py` 中用墙体、四边凹槽框和嵌入式翘板按钮创建开关：

- 墙体：固定盒体；
- 开关底座：固定盒体；
- 白色部分：四条边组成凹槽；
- 黑色翘板按钮：嵌入凹槽，通过绕 Y 轴的转动关节运动，上端按下和下端按下分别代表 ON/OFF。

`wall_switch_env.py` 提供 `set_switch_state(True/False)`，可以让翘板转到两个不同状态。后续可以把这个状态函数接到接触检测和机器人手部动作上。

# 墙面开关资产

`wall_switch.xml` 是开关尺寸和颜色的 MuJoCo 参考模型。当前 Newton 场景为了和桌面场景保持一致，直接在 `wall_switch_env.py` 中用三个盒体创建墙、开关底座和拨杆：

- 墙体：固定盒体；
- 开关底座：固定盒体；
- 黑色按钮：通过沿 X 方向的滑动关节按压，按下和弹出位置分别代表 ON/OFF。

`wall_switch_env.py` 提供 `set_switch_state(True/False)`，可以让按钮按下或弹回。后续可以把这个状态函数接到接触检测和机器人手部动作上。

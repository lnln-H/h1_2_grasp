# PC3 / PC5 日常 tmux 启停流程

当前日常操作入口；设备分工与默认参数按本目录 `pc3.launch.py`、`pc5.launch.py` 核对。安装记录见[机载部署记录](ONBOARD_DEPLOYMENT.md)，旧方案见[部署导航](README.md#历史资料)。

适用分工：PC3 `192.168.123.163` 运行原 bridge、站立/遥控/抓取；PC5 `192.168.123.165` 运行三相机、Inspire、Livox、FoundationPose/SAM2；笔记本只接收话题并运行可视化。

本文按用户反馈“编译已完成”整理，复用现有入口，没有新增启动检查、守护、自动重启或控制逻辑。编译完成后仍需将生成的依赖安装进对应环境，并完成一次实际启动验证；本文本身不代表这些验证已完成。

## 0. 首次使用 tmux

分别登录 PC3、PC5，在各自终端执行：

```bash
tmux -V
```

如果提示命令不存在，需要先安装 tmux。机器可以访问 Ubuntu 软件源时执行以下命令；不能联网时先准备对应 ARM64 / Ubuntu 20.04 的离线安装包。若上电后时钟不正确，先完成第 1 节对时再联网安装。这是首次准备，日常启动不用重复安装。

```bash
sudo apt install tmux
```

三相机序列号与手部串口使用 PC5 已有 `/home/unitree/h1_deployment/site.env`；雷达使用已有 MID360 配置。总 launch 默认同时启动右腕、头部、左腕三台相机，现场配置应与实际接线一致。

## 1. 每次上电：先从笔记本给两台电脑对时

在**笔记本本机的交互终端**执行，不能放进机器人上的后台 launch。需要 sudo 密码时，在终端输入对应机器的密码。

```bash
H1_PC5_SSH=unitree@192.168.123.163 bash /home/lnln/sim/newton_h1_2_scene/realworld/connect_pc5.sh --sync-only
H1_PC5_SSH=unitree@192.168.123.165 bash /home/lnln/sim/newton_h1_2_scene/realworld/connect_pc5.sh --sync-only
```

脚本名字仍为 `connect_pc5.sh`，通过原有 `H1_PC5_SSH` 参数指定目标。两次均显示对时通过后，再启动下文的驱动和运控。重启后需要重新执行；这是一次性对时，不是持续时钟同步。运行中发现时钟问题时，先停止相关程序，再重新对时和启动。

## 2. 先启动 PC5：传感器与识别

从笔记本打开一个终端，登录 PC5 并新建会话：

```bash
ssh unitree@192.168.123.165
tmux new-session -s h1_pc5
```

**进入 tmux 窗口后**，再粘贴以下命令：

```bash
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate ros2_humble
ros2 launch /home/unitree/sim/newton_h1_2_scene/realworld/deployment/pc5.launch.py
```

总入口会调用原三相机脚本、原手部驱动、原 Livox 驱动和原识别 launch。识别进程自行激活 `pose_tracker` 环境，默认 `foundationpose_engine=torch`，使用已批准的 `POSE_TRACKER_SAM2_COMPILED=0`。网卡默认 `eth10`。

观察启动输出：各组件应持续运行，不能只凭 tmux 会话存在就判断驱动正常。若出现相机序列号、串口权限、雷达配置或 Python 导入错误，先处理该组件的问题。识别模型首次加载/预热可能需要等待；物体尚未注册时，没有物体位姿输出不等于进程没有启动。

确认输出正常后，按 **Ctrl+b，松开，再按 d** 脱离会话，程序继续运行。随后可以 `exit` 退出 SSH。

## 3. 再启动 PC3：bridge 与运控

从笔记本另开终端，登录 PC3 并新建会话：

```bash
ssh unitree@192.168.123.163
tmux new-session -s h1_pc3
```

**进入 tmux 窗口后**，再粘贴：

```bash
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate h1_control
ros2 launch /home/unitree/sim/newton_h1_2_scene/realworld/deployment/pc3.launch.py
```

入口使用 `/home/unitree/humanoid_bridge_ws` 的原 bridge 和 `realworld/grasp/run.sh --execute`；网卡默认 `eth10`，IK 默认 `solve_then_interpolate`。腰部参与 IK 的已有配置保持开启。

启动 launch 不会自动开启站立策略。按现有遥控流程操作，具体以终端提示和现有接管检查为准：

| 操作 | 原有按键与作用 |
| --- | --- |
| 进入 debug 接管条件 | `L2 + R2`；等待终端确认接管条件满足 |
| 启动控制、进入默认姿态 | `L2 + START`，此时站立策略仍未开启 |
| 初始化站立策略 | `L1 + R1 + A`，进入 STILL 模式 |
| 开关遥控行走 | `A`，开启前先回中摇杆 |
| 开始/结束右臂抓取 | `X` |
| 复位行走与抓取状态 | `B`，请求任务收尾；不等同停止整个控制程序 |
| 停止机器人控制 | `L1 + Up + A`，另保留原组合 `L2 + Up + Left` |

程序可以留在 tmux 中。需要脱离时同样按 **Ctrl+b，再按 d**。

## 4. 笔记本只启动可视化

在**笔记本本机**执行：

```bash
bash /home/lnln/sim/newton_h1_2_scene/realworld/deployment/laptop.sh viewer
```

按终端打印的地址打开查看器。该入口带有 `--observe-client`，用于观察机器人内置电脑发布的数据。笔记本不再重复启动 bridge、tracker 或 grasp。笔记本换网卡时，按已有 `site.env` 配置实际网卡名。

## 5. 断开后重连、查看日志、重启单机

重连 PC5：

```bash
ssh unitree@192.168.123.165
tmux attach-session -t h1_pc5
```

重连 PC3：

```bash
ssh unitree@192.168.123.163
tmux attach-session -t h1_pc3
```

在各自机器上用 `tmux ls` 查看会话。提示会话已存在时，使用上面的 attach 命令，先查看原程序状态；不要重复启动一套 launch。会话存在但停在 shell 提示符，说明前台 launch 已退出，需要查看前面的错误。

查看最近终端输出，在对应机器的另一个 SSH 终端执行：

```bash
# PC5：最近约 120 行
tmux capture-pane -p -S -120 -t h1_pc5:0.0
```

```bash
# PC3：最近约 120 行
tmux capture-pane -p -S -120 -t h1_pc3:0.0
```

也可在 tmux 内按 `Ctrl+b` 再按 `[` 进入历史查看，按 `Esc` 返回。终端历史保存在 tmux 内存中，不是断电后保留的日志文件。

需要重启某台的 launch 时，先按下节停控顺序处理，再 attach 对应会话，按一次 `Ctrl+C`，等 launch 退出并返回 shell 提示符后，重新执行该机的 `ros2 launch ...` 命令。PC5 总 launch 重启会同时重启四类组件；这里没有单组件自动重启逻辑。

## 6. 每次关机：先停控，再停 PC5，最后关机

1. 按现场原有方式让机器人处于可停止站立输出的状态。运行中可先按 `B` 取消行走并请求抓取收尾，等待任务收尾；`B` 不是停控键。
2. 在遥控器执行原停控组合 `L1 + Up + A`，在 PC3 日志中确认 `Stopped robot control.`。停止控制会停止站立控制输出，不能用关闭 SSH 或直接断电代替这一步。
3. attach PC3 的 `h1_pc3` 会话，按一次 `Ctrl+C`，等整个 launch 退出。若出现 `BODY STOP NOT CONFIRMED`，表示停控未确认，应按现场停机流程处理。
4. attach PC5 的 `h1_pc5` 会话，按一次 `Ctrl+C`，等传感器与识别进程退出。
5. 已返回 shell 提示符后，可在各自 tmux 窗口执行 `exit` 关闭空会话。
6. 两机服务退出后，再按正常系统/机器人关机流程操作。单独关机对应电脑的命令是 `sudo shutdown -h now`，随后 SSH 会断开。

快捷键区别：

| 操作 | 结果 |
| --- | --- |
| `Ctrl+b`，再按 `d` | 脱离 tmux，程序继续运行 |
| 关闭 SSH 窗口 | tmux 内的程序通常继续运行 |
| `Ctrl+C` | 请求退出当前前台 launch；PC3 会进入原停控/清理流程 |
| 机器人电脑断电或重启 | 进程和 tmux 会话结束；下次重新对时并启动 |

tmux 不提供开机自启、断电续跑或失败重启。日常顺序为：**两机对时 → PC5 → PC3 → 笔记本可视化；结束时先停控并退出 PC3，再退出 PC5，最后关机。**

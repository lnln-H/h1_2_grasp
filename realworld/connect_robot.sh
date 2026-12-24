#!/usr/bin/env bash
# Synchronize a robot computer (PC3 / PC5) before SSH.
set -euo pipefail
# H1_PC5_SSH remains accepted for existing deployment callers.
robot_host="${H1_ROBOT_SSH:-${H1_PC5_SSH:-unitree@192.168.123.165}}"
mode="${1:---connect}"
if [[ "$mode" == --watch ]]; then
    interval="${2:-300}"
    if [[ ! "$interval" =~ ^[0-9]+$ ]] || (( 10#$interval < 10 )) || (( $# > 2 )); then
        echo '用法: connect_robot.sh --watch [间隔秒数（整数，至少 10，默认 300）]' >&2
        exit 2
    fi
    if [[ ! -t 0 ]]; then
        echo '定时对时需要交互终端，不能在后台运行。' >&2
        exit 1
    fi
    echo "每隔 ${interval} 秒同步机器人时间；按 Ctrl+C 停止。"
    while true; do
        if ! bash "$0" --sync-only; then
            echo "对时失败，将在 ${interval} 秒后重试。" >&2
        fi
        sleep "$interval"
    done
fi
if [[ ( "$mode" != --connect && "$mode" != --sync-only ) || $# -gt 1 ]]; then
    echo "用法: bash /home/lnln/sim/newton_h1_2_scene/realworld/connect_robot.sh [--connect|--sync-only|--watch [间隔秒数]]" >&2
    exit 2
fi
if [[ ! -t 0 ]]; then
    echo '需要交互终端输入机器人 sudo 密码；不能在后台或 ROS launch 内运行。' >&2
    exit 1
fi
ssh_options=(-o ConnectTimeout=5 -o BatchMode=yes)
if ! ssh "${ssh_options[@]}" "$robot_host" 'true'; then
    echo "无法用 SSH 密钥连接 $robot_host，请先按既有方式配置 SSH 登录。" >&2
    exit 1
fi
password_required=false
if ! ssh "${ssh_options[@]}" "$robot_host" 'sudo -n true' 2>/dev/null; then
    password_required=true
    read -r -s -p "请输入 $robot_host 的 sudo 密码（不会显示）: " robot_sudo_password
    printf '\n'
fi
# Capture local time only after the password prompt has finished.
local_epoch="$(date -u +%s.%N)"
if [[ "$password_required" == true ]]; then
    if ! printf '%s\n' "$robot_sudo_password" | ssh "${ssh_options[@]}" "$robot_host" \
        "sudo -S -p '' date -u -s '@$local_epoch' >/dev/null"; then
        unset robot_sudo_password
        echo '机器人时间设置失败，请检查 sudo 密码与权限。' >&2
        exit 1
    fi
    unset robot_sudo_password
else
    ssh "${ssh_options[@]}" "$robot_host" "sudo -n date -u -s '@$local_epoch' >/dev/null"
fi
local_before="$(date -u +%s.%N)"
remote_epoch="$(ssh "${ssh_options[@]}" "$robot_host" 'date -u +%s.%N')"
local_after="$(date -u +%s.%N)"
if [[ ! "$remote_epoch" =~ ^[0-9]+\.[0-9]{9}$ ]]; then
    echo '无法读取机器人时间，同步未确认。' >&2
    exit 1
fi
if ! python3 - "$local_before" "$remote_epoch" "$local_after" <<'PY'
import sys
before, remote, after = map(float, sys.argv[1:])
offset = remote - (before + after) / 2
uncertainty = (after - before) / 2
print(f'机器人与本机时差估计 {offset:+.3f} 秒，测量不确定度 ±{uncertainty:.3f} 秒。')
if uncertainty < 0 or abs(offset) + uncertainty > 0.25:
    print('时间同步未通过：偏差和测量不确定度之和超过 0.25 秒。', file=sys.stderr)
    sys.exit(1)
PY
then
    exit 1
fi
printf '%s\n' '注意：这是一次性对时；时间可能漂移，并不等同硬件或 NTP 持续同步。'
if [[ "$mode" == --connect ]]; then
    exec ssh "$robot_host"
fi

#!/usr/bin/env bash
set -euo pipefail
if [[ "${1:-}" == --help ]]; then
    echo '用法: sudo bash run.sh check [--gpu|--models] | tracker [ROS launch 参数] | shell'
    echo '环境覆盖: H1_TRACKER_IMAGE, H1_DDS_INTERFACE, H1_TRACKER_CACHE_VOLUME, H1_SCENE_ROOT'
    exit 0
fi
[[ "$(uname -m)" == aarch64 ]] || { echo '请在 ARM64 PC5 运行。' >&2; exit 1; }
mode="${1:-tracker}"
(( $# )) && shift
case "$mode" in check|tracker|shell) ;; *) echo "未知模式: $mode" >&2; exit 2 ;; esac
image="${H1_TRACKER_IMAGE:-h1-pc5-tracker:l4t-r35.3.1-torch2.5.1-cu122-v1}"
interface="${H1_DDS_INTERFACE:-eth10}"
scene="${H1_SCENE_ROOT:-/home/unitree/sim/newton_h1_2_scene}"
volume="${H1_TRACKER_CACHE_VOLUME:-h1-pc5-tracker-cache-v1}"
uid="${SUDO_UID:-$(id -u)}"
gid="${SUDO_GID:-$(id -g)}"
options=(--rm --runtime nvidia --network host --init --stop-timeout 20
         --user "$uid:$gid"
         --env HOME=/home/unitree --env ROS_DOMAIN_ID=0 --env ROS_LOCALHOST_ONLY=0
         --env RMW_IMPLEMENTATION=rmw_cyclonedds_cpp --env "H1_DDS_INTERFACE=$interface"
         --mount "type=volume,src=$volume,dst=/home/unitree/.cache/pose-tracker-core")
for group in $(id -G "${SUDO_USER:-$(id -un)}"); do options+=(--group-add "$group"); done
if [[ -t 0 && -t 1 ]]; then options+=(-it); fi
if [[ "$mode" == tracker ]]; then
    [[ "$interface" =~ ^[a-zA-Z0-9_.:-]+$ && -d "/sys/class/net/$interface" ]] || { echo "DDS 网卡不存在: $interface" >&2; exit 1; }
    [[ -d "$scene" ]] || { echo "物体模型所属项目不存在: $scene" >&2; exit 1; }
    options+=(--name h1-pc5-tracker --mount "type=bind,src=$scene,dst=/home/unitree/sim/newton_h1_2_scene,readonly")
fi
exec docker run "${options[@]}" "$image" "$mode" "$@"

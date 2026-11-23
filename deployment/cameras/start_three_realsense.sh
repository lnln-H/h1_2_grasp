#!/usr/bin/env bash
# PC5 launcher: one foreground ROS launch owns all three camera nodes.
set -eo pipefail
head_enabled=false
left_enabled=false
right_enabled=false
if (( $# == 0 )); then
    head_enabled=true
    left_enabled=true
    right_enabled=true
fi
for option in "$@"; do
    case "$option" in
        --head) head_enabled=true ;;
        --left) left_enabled=true ;;
        --right) right_enabled=true ;;
        -h|--help)
            echo 'Usage: bash start_three_realsense.sh [--head] [--left] [--right]'
            echo 'Without flags all cameras are enabled.'
            exit 0 ;;
        *) echo "Unknown camera option: $option" >&2; exit 2 ;;
    esac
done
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate ros2_humble
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
interface="${REALSENSE_DDS_INTERFACE:-eth10}"
if [[ ! "$interface" =~ ^[a-zA-Z0-9_.:-]+$ ]] || [[ ! -d "/sys/class/net/$interface" ]]; then
    echo "Invalid or missing DDS interface: $interface" >&2
    exit 1
fi
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$interface\"/></Interfaces></General></Domain></CycloneDDS>"
if pgrep -f '[r]ealsense2_camera_node' >/dev/null; then
    echo 'RealSense camera node already running. Stop its launcher first; refusing a duplicate.' >&2
    exit 1
fi
ros2 pkg prefix realsense2_camera >/dev/null
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec ros2 launch "$script_dir/three_realsense.launch.py" \
    "enable_head:=$head_enabled" "enable_left:=$left_enabled" "enable_right:=$right_enabled"

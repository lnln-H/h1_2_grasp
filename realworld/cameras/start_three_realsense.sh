#!/usr/bin/env bash
# Robot-side launcher: one foreground ROS launch owns the selected cameras.
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# PC4 keeps the original launcher name; only its adjacent hardware config differs.
pc4_config=false
if [[ -f "$script_dir/pc4.site.env" ]]; then
    source "$script_dir/pc4.site.env"
    pc4_config=true
    export REALSENSE_ROS_SETUP="$PC4_SENSOR_WORKSPACE/install/setup.bash"
    export REALSENSE_DDS_INTERFACE="$PC4_INTERFACE"
    export REALSENSE_PROFILE_STYLE=legacy REALSENSE_DDS_LARGE_BUFFERS=1
    export REALSENSE_RIGHT_SERIAL REALSENSE_HEAD_SERIAL REALSENSE_LEFT_SERIAL
fi
head_enabled=false
left_enabled=false
right_enabled=false
if (( $# == 0 )); then
    head_enabled=true
    if [[ "$pc4_config" == false || -n "${REALSENSE_LEFT_SERIAL:-}" ]]; then
        left_enabled=true
    fi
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
if [[ -n "${REALSENSE_ROS_SETUP:-}" ]]; then
    source "$REALSENSE_ROS_SETUP"
else
    source /home/unitree/miniforge3/etc/profile.d/conda.sh
    conda activate pose_tracker
    source /home/unitree/sensor_py312_ws/install/local_setup.bash
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
interface="${REALSENSE_DDS_INTERFACE:-eth10}"
if [[ ! "$interface" =~ ^[a-zA-Z0-9_.:-]+$ ]] || [[ ! -d "/sys/class/net/$interface" ]]; then
    echo "Invalid or missing DDS interface: $interface" >&2
    exit 1
fi
dds_internal=''
if [[ "${REALSENSE_DDS_LARGE_BUFFERS:-0}" == 1 ]]; then
    dds_internal='<Internal><SocketReceiveBufferSize min="4MB"/><SocketSendBufferSize min="1MB"/></Internal>'
fi
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$interface\"/></Interfaces></General>$dds_internal</Domain></CycloneDDS>"
if pgrep -f '[r]ealsense2_camera_node' >/dev/null; then
    echo 'RealSense camera node already running. Stop its launcher first; refusing a duplicate.' >&2
    exit 1
fi
ros2 pkg prefix realsense2_camera >/dev/null
exec ros2 launch "$script_dir/three_realsense.launch.py" \
    "enable_head:=$head_enabled" "enable_left:=$left_enabled" "enable_right:=$right_enabled"

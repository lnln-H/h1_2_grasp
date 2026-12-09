#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[[ -f "$here/site.env" ]] && source "$here/site.env"
interface="${PC5_INTERFACE:-eth10}"
prefix=/home/unitree/miniforge3
require_interface() {
    [[ "$interface" =~ ^[a-zA-Z0-9_.:-]+$ && -d "/sys/class/net/$interface" ]] || { echo "网卡不存在: $interface" >&2; exit 1; }
}
activate_ros() {
    source "$prefix/etc/profile.d/conda.sh"
    conda activate ros2_humble
    export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$interface\"/></Interfaces></General></Domain></CycloneDDS>"
}
case "${1:-help}" in
    check)
        uname -m
        cat /etc/os-release
        require_interface
        activate_ros
        python -c 'import rclpy; print("ROS Python OK")'
        command -v rs-enumerate-devices
        ros2 pkg prefix realsense2_camera
        dependencies="$(LD_LIBRARY_PATH=/home/unitree/h1_driver_syslibs:/home/unitree/sensor_native/lib ldd /home/unitree/dfx_inspire_service/build/inspire_h1)"
        printf '%s\n' "$dependencies"
        [[ "$dependencies" != *'not found'* ]] || exit 1
        dependencies="$(ldd "$prefix/envs/ros2_humble/lib/realsense2_camera/realsense2_camera_node")"
        printf '%s\n' "$dependencies"
        [[ "$dependencies" != *'not found'* ]] || exit 1
        echo '依赖检查通过；此检查不启动驱动或发送指令。'
        ;;
    enumerate)
        activate_ros
        exec rs-enumerate-devices -s
        ;;
    cameras)
        shift
        (( $# )) || set -- --right
        for option in "$@"; do
            case "$option" in
                --right) name=RIGHT ;;
                --left) name=LEFT ;;
                --head) name=HEAD ;;
                *) echo "不支持的相机选项: $option" >&2; exit 2 ;;
            esac
            key="REALSENSE_${name}_SERIAL"
            [[ "${!key}" =~ ^[0-9]+$ ]] || { echo "先在 site.env 填写 $key" >&2; exit 1; }
            export "$key"
        done
        export REALSENSE_DDS_INTERFACE="$interface"
        exec bash "$here/cameras/start_three_realsense.sh" "$@"
        ;;
    hands)
        require_interface
        port="${INSPIRE_SERIAL:-/dev/ttyUSB0}"
        [[ -c "$port" && -r "$port" && -w "$port" ]] || { echo "串口不存在或没有权限: $port；确认设备并按 README 配置 dialout。" >&2; exit 1; }
        pgrep -x inspire_h1 >/dev/null && { echo 'inspire_h1 已运行，拒绝重复启动。' >&2; exit 1; }
        cd /home/unitree/dfx_inspire_service/build
        exec env -u CYCLONEDDS_URI LD_LIBRARY_PATH=/home/unitree/h1_driver_syslibs:/home/unitree/sensor_native/lib ./inspire_h1 -s "$port" --network "$interface"
        ;;
    lidar)
        require_interface
        activate_ros
        source /home/unitree/livox_ws/install/local_setup.bash
        exec ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
            -p user_config_path:=/home/unitree/livox_ws/src/livox_ros_driver2/config/MID360_config.json \
            -p xfer_format:=0 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0 -p output_data_type:=0 -p frame_id:=livox_frame
        ;;
    *) echo '用法: bash pc5.sh check|enumerate|cameras [--right --head --left]|hands|lidar' ;;
esac

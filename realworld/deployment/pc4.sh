#!/usr/bin/env bash
# PC4 Ubuntu 22.04 / x86_64: system Humble, isolated camera overlay, native hand DDS.
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$here/pc4.site.env"
interface="${PC4_INTERFACE:?PC4_INTERFACE is required}"
require_interface() {
    [[ "$interface" =~ ^[a-zA-Z0-9_.:-]+$ && -d "/sys/class/net/$interface" ]] || { echo "网卡不存在: $interface" >&2; exit 1; }
}
activate_ros() {
    source "$PC4_ROS_SETUP"
    source "$PC4_SENSOR_WORKSPACE/install/local_setup.bash"
    export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$interface\"/></Interfaces></General></Domain></CycloneDDS>"
}
case "${1:-help}" in
    check)
        require_interface
        (( $(< /proc/sys/net/core/rmem_max) >= 4194304 && $(< /proc/sys/net/core/wmem_max) >= 1048576 )) || {
            echo 'DDS 缓冲上限过小；请加载 /etc/sysctl.d/90-h1-camera-dds.conf。' >&2; exit 1;
        }
        activate_ros
        /usr/bin/python3 -c 'import rclpy, diagnostic_updater; print("ROS Python OK")'
        ros2 pkg prefix realsense2_camera
        dependencies="$(ldd "$PC4_SENSOR_WORKSPACE/install/realsense2_camera/lib/realsense2_camera/realsense2_camera_node")"
        printf '%s\n' "$dependencies"
        [[ "$dependencies" != *'not found'* ]] || exit 1
        dependencies="$(env -u LD_LIBRARY_PATH ldd "$here/bin/inspire_h1")"
        printf '%s\n' "$dependencies"
        [[ "$dependencies" != *'not found'* ]] || exit 1
        [[ -r "$INSPIRE_SERIAL" && -w "$INSPIRE_SERIAL" ]] || { echo "串口无访问权限: $INSPIRE_SERIAL" >&2; exit 1; }
        env -u LD_LIBRARY_PATH -u CYCLONEDDS_URI "$here/bin/inspire_h1" --help
        echo '依赖与串口权限检查通过；没有启动相机或发送手部命令。'
        ;;
    enumerate) exec /usr/local/bin/rs-enumerate-devices -s ;;
    cameras)
        shift
        (( $# )) || set -- --right --head
        for option in "$@"; do
            case "$option" in
                --right) name=RIGHT ;;
                --head) name=HEAD ;;
                --left) name=LEFT ;;
                *) echo "不支持的相机选项: $option" >&2; exit 2 ;;
            esac
            key="REALSENSE_${name}_SERIAL"
            [[ "${!key}" =~ ^[0-9]+$ ]] || { echo "请配置 $key" >&2; exit 1; }
            export "$key"
        done
        require_interface
        export ROS_DOMAIN_ID=0 REALSENSE_DDS_INTERFACE="$interface"
        export REALSENSE_ROS_SETUP="$PC4_SENSOR_WORKSPACE/install/setup.bash"
        export REALSENSE_PROFILE_STYLE=legacy
        export REALSENSE_DDS_LARGE_BUFFERS=1
        exec bash "$here/cameras/start_three_realsense.sh" "$@"
        ;;
    hands)
        require_interface
        [[ -c "$INSPIRE_SERIAL" && -r "$INSPIRE_SERIAL" && -w "$INSPIRE_SERIAL" ]] || { echo "串口不存在或无权限: $INSPIRE_SERIAL" >&2; exit 1; }
        pgrep -x inspire_h1 >/dev/null && { echo '手部驱动已运行，拒绝重复启动。' >&2; exit 1; }
        cd "$here/bin"
        # Native Unitree SDK DDS must not load the system ROS DDS libraries.
        exec env -u LD_LIBRARY_PATH -u CYCLONEDDS_URI ./inspire_h1 -s "$INSPIRE_SERIAL" --network "$interface"
        ;;
    *) echo '用法: bash pc4.sh check|enumerate|cameras [--right --head]|hands' ;;
esac

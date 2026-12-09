#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[[ -f "$here/site.env" ]] || { echo '先复制 site.env.example 为 site.env 并填写现场配置。' >&2; exit 1; }
source "$here/site.env"
project="${PROJECT_ROOT:-/home/lnln/sim/newton_h1_2_scene}"
tracker="${TRACKER_ROOT:-/home/lnln/pose_tracker_ros2}"
export H1_BRIDGE_WORKSPACE="${H1_BRIDGE_WORKSPACE:-/home/lnln/sim/sairol_ws}"
export UNITREE_NETWORK_INTERFACE="${LAPTOP_INTERFACE:?填写 LAPTOP_INTERFACE}"
[[ "$UNITREE_NETWORK_INTERFACE" =~ ^[a-zA-Z0-9_.:-]+$ && -d "/sys/class/net/$UNITREE_NETWORK_INTERFACE" ]] || { echo '控制电脑网卡不存在。' >&2; exit 1; }
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
command="${1:-help}"
(( $# )) && shift
cd "$project"
case "$command" in
    bridge)
        source realworld/env/activate_ros2.sh
        source realworld/env/setup_unitree.sh
        exec ros2 run robot_bridge H1_2_bridge --ros-args --params-file "$H1_BRIDGE_WORKSPACE/src/humanoid_bridge/robot_bridge/params/H1_2_config.yaml" "$@"
        ;;
    tracker)
        eval "$(/home/lnln/.pixi/bin/pixi shell-hook --manifest-path "$tracker/pixi.toml" --shell bash --locked)"
        source "$project/realworld/env/setup_unitree.sh"
        source "$tracker/install/local_setup.bash"
        exec ros2 launch pose_tracker_bringup tracker.launch.py image:=/camera/right/color/image_raw depth:=/camera/right/aligned_depth_to_color/image_raw camera_info:=/camera/right/color/camera_info manual_prompt:=false "$@"
        ;;
    grasp) exec bash realworld/grasp/run.sh "$@" ;;
    viewer)
        source realworld/env/activate_ros2.sh
        source realworld/env/setup_unitree.sh
        source "$tracker/install/local_setup.bash"
        cd realworld/visualization
        exec python -m h1_2_viewer.cli --config h1_2_viewer/config/h1_2_live.yaml --observe-client --serve --language zh "$@"
        ;;
    sync)
        export H1_PC5_SSH="${PC5_SSH:?填写 PC5_SSH}"
        exec bash realworld/connect_pc5.sh --sync-only
        ;;
    check)
        source realworld/env/activate_ros2.sh
        source realworld/env/setup_unitree.sh
        source "$tracker/install/local_setup.bash"
        ros2 pkg prefix robot_bridge
        ros2 pkg prefix pose_tracker_bringup
        python -c 'import rclpy, numpy, scipy, onnxruntime; print("控制环境导入 OK")'
        echo '仅本地环境检查通过；没有启动 bridge 或发送运动指令。'
        ;;
    *) echo '用法: bash laptop.sh check|bridge|tracker|grasp [原入口参数]|viewer|sync' ;;
esac

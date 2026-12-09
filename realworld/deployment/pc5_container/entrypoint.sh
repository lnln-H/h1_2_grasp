#!/usr/bin/env bash
set -eo pipefail
prefix=/home/unitree/miniforge3/envs/pose_tracker
workspace=/home/unitree/pose_tracker_ros2
export CONDA_PREFIX="$prefix" CUDA_HOME=/usr/local/cuda-12.2 CUDA_PATH=/usr/local/cuda-12.2
export PATH="$prefix/bin:$CUDA_HOME/bin:$PATH"
source "$prefix/setup.bash"
source "$workspace/install/local_setup.bash"
export PYTHONPATH="$workspace/core/src${PYTHONPATH:+:$PYTHONPATH}"
# Use the already-tested Jetson CUDA upgrade compatibility library, not the
# CUDA stub or a desktop NVIDIA driver. The host kernel/BSP stays unchanged.
export LD_LIBRARY_PATH="$CUDA_HOME/compat:$prefix/lib:$CUDA_HOME/targets/aarch64-linux/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export POSE_TRACKER_CACHE="${POSE_TRACKER_CACHE:-/home/unitree/.cache/pose-tracker-core}"
export POSE_TRACKER_SAM2_COMPILED=0
export TORCH_EXTENSIONS_DIR="$POSE_TRACKER_CACHE/torch_extensions"
export TORCHINDUCTOR_CACHE_DIR="$POSE_TRACKER_CACHE/objects/inductor"
export WARP_CACHE_PATH="$POSE_TRACKER_CACHE/warp"
mode="${1:-tracker}"
(( $# )) && shift
case "$mode" in
    tracker)
        interface="${H1_DDS_INTERFACE:-eth10}"
        [[ "$interface" =~ ^[a-zA-Z0-9_.:-]+$ && -d "/sys/class/net/$interface" ]] || { echo "DDS 网卡不存在: $interface" >&2; exit 1; }
        export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$interface\"/></Interfaces></General></Domain></CycloneDDS>"
        exec ros2 launch pose_tracker_bringup tracker.launch.py \
            foundationpose_engine:=torch manual_prompt:=false \
            image:=/camera/right/color/image_raw \
            depth:=/camera/right/aligned_depth_to_color/image_raw \
            camera_info:=/camera/right/color/camera_info "$@"
        ;;
    check) exec python /opt/h1-container/check.py "$@" ;;
    shell) exec bash --noprofile --norc "$@" ;;
    *) exec "$mode" "$@" ;;
esac

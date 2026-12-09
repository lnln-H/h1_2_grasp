#!/usr/bin/env bash
# Run on PC5 only after GPU dependencies have been installed successfully.
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == --help ]]; then
    echo '用法: bash prepare_context.sh /home/unitree/h1_container_contexts/pc5-tracker-v1'
    exit 0
fi
[[ $# == 1 ]] || { echo '需要指定一个尚不存在的构建目录；见 --help。' >&2; exit 2; }
[[ "$(uname -m)" == aarch64 ]] || { echo '请在 ARM64 PC5 执行，不可打包本机 x86 环境。' >&2; exit 1; }
grep -Eq '^# R35 .*REVISION: 3\.1([,[:space:]]|$)' /etc/nv_tegra_release || { echo '此配方针对 L4T R35.3.1。' >&2; exit 1; }
prefix=/home/unitree/miniforge3/envs/pose_tracker
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate "$prefix"
source "$prefix/setup.bash"
source /home/unitree/pose_tracker_ros2/install/local_setup.bash
export CUDA_HOME=/usr/local/cuda-12.2
export LD_LIBRARY_PATH="$CUDA_HOME/compat:$prefix/lib:$CUDA_HOME/targets/aarch64-linux/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="/home/unitree/pose_tracker_ros2/core/src${PYTHONPATH:+:$PYTHONPATH}"
export POSE_TRACKER_CACHE=/home/unitree/.cache/pose-tracker-core POSE_TRACKER_SAM2_COMPILED=0
python "$here/check.py" --imports
exec python "$here/prepare_context.py" "$1"

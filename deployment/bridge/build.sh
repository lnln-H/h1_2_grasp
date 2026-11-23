#!/usr/bin/env bash
# All generated source/build/install/log files stay under this project.
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/activate_ros2.sh"
python "$script_dir/prepare.py"
if [[ "${1:-}" == --prepare-only ]]; then
    exit 0
fi
cd "$script_dir/../../outputs/bridge_ws"
colcon build --symlink-install \
    --packages-ignore booster_interface aimdk_msgs \
    --packages-select bridge_interface unitree_go unitree_hg unitree_api robot_bridge \
    --cmake-args -DBUILD_BOOSTER_T1=OFF -DBUILD_AGIBOT_X2=OFF \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER="$CC" -DCMAKE_CXX_COMPILER="$CXX" \
    -DPython_EXECUTABLE="$CONDA_PREFIX/bin/python" \
    -DPYTHON_EXECUTABLE="$CONDA_PREFIX/bin/python"

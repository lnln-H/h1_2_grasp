#!/usr/bin/env bash
set -e
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/../env/activate_ros2.sh"
# Reuse only the built interfaces, without activating the tracker's Python env.
tracker_workspace="${H1_POSE_TRACKER_WORKSPACE:-/home/lnln/pose_tracker_ros2}"
if [[ -f "$tracker_workspace/install/local_setup.bash" ]]; then
    source "$tracker_workspace/install/local_setup.bash"
fi
source "$script_dir/../env/setup_unitree.sh"
if [[ "${1:-}" == "--pose-debug" ]]; then
    shift
    exec python "$script_dir/pose_debug.py" "$@"
fi
exec python "$script_dir/real_grasp.py" "$@"

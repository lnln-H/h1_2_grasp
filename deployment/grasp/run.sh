#!/usr/bin/env bash
set -e
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/../bridge/activate_ros2.sh"
# Reuse only the built interfaces, without activating the tracker's Python env.
if [[ -f /home/lnln/pose_tracker_ros2/install/local_setup.bash ]]; then
    source /home/lnln/pose_tracker_ros2/install/local_setup.bash
fi
source "$script_dir/../bridge/setup_unitree.sh"
exec python "$script_dir/real_grasp.py" "$@"

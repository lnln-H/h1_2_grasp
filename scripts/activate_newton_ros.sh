#!/usr/bin/env bash
# Source the simulation environment and the tracker's existing message interfaces.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo 'Use: source scripts/activate_newton_ros.sh' >&2
    exit 1
fi

_h1_activate_sim_ros() {
    local repo_dir env_prefix tracker_repo
    repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)" || return 1
    env_prefix="$repo_dir/.pixi/envs/default"
    tracker_repo="${POSE_TRACKER_REPO:-/home/lnln/pose_tracker_ros2}"
    if [[ ! -f "$env_prefix/setup.bash" || ! -x "$env_prefix/bin/python" ]]; then
        echo "Simulation ROS environment missing: $env_prefix; run scripts/setup_newton_ros_humble.sh" >&2
        return 1
    fi
    if [[ ! -f "$tracker_repo/install/local_setup.bash" || ! -d "$tracker_repo/install/pose_tracker_msgs" ]]; then
        echo "Build pose_tracker_ros2 first; interfaces missing under $tracker_repo/install" >&2
        return 1
    fi
    tracker_repo="$(cd "$tracker_repo" && pwd)" || return 1
    source "$env_prefix/setup.bash" || return 1
    source "$tracker_repo/install/local_setup.bash" || return 1
    export PATH="$env_prefix/bin:$PATH"
    export PYTHONPATH="$repo_dir:$repo_dir/src${PYTHONPATH:+:$PYTHONPATH}"
    export POSE_TRACKER_REPO="$tracker_repo"
}

if _h1_activate_sim_ros; then
    unset -f _h1_activate_sim_ros
else
    unset -f _h1_activate_sim_ros
    return 1
fi

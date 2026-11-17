#!/usr/bin/env bash
# Create an isolated Newton + ROS 2 Humble CPython 3.12 environment.
set -euo pipefail

repo_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
tracker_repo=${POSE_TRACKER_REPO:-/home/lnln/pose_tracker_ros2}
pixi_bin=${PIXI_BIN:-$(command -v pixi || true)}
uv_bin=${UV_BIN:-$(command -v uv || true)}
env_prefix="$repo_dir/.pixi/envs/default"
uv_cache=${UV_CACHE_DIR:-"$HOME/.cache/newton-ros-uv"}
workspace="$repo_dir/ros_ws"

test -n "$pixi_bin" || { echo "pixi is not on PATH" >&2; exit 2; }
test -n "$uv_bin" || { echo "uv is not on PATH" >&2; exit 2; }
test -d "$tracker_repo/src/pose_tracker_msgs" || {
    echo "pose_tracker_msgs source not found: $tracker_repo/src/pose_tracker_msgs" >&2; exit 2;
}

export UV_CONCURRENT_DOWNLOADS=${UV_CONCURRENT_DOWNLOADS:-1}
export UV_CONCURRENT_BUILDS=${UV_CONCURRENT_BUILDS:-1}
export UV_CONCURRENT_INSTALLS=${UV_CONCURRENT_INSTALLS:-1}

cd "$repo_dir"
"$pixi_bin" install --concurrent-downloads "${PIXI_CONCURRENT_DOWNLOADS:-1}" \
    --concurrent-solves "${PIXI_CONCURRENT_SOLVES:-1}"

python_version=$("$env_prefix/bin/python" -c 'import sys; print(".".join(map(str, sys.version_info[:2])))')
test "$python_version" = "3.12" || { echo "Expected Python 3.12, got $python_version" >&2; exit 2; }

# Preserve RoboStack files.  An exact uv sync would delete rclpy/ros2 files
# because they are Conda-managed rather than uv-managed.
UV_CACHE_DIR="$uv_cache" UV_PROJECT_ENVIRONMENT="$env_prefix" \
    "$uv_bin" sync --locked --no-editable --inexact --extra newton --extra vision \
    --python "$env_prefix/bin/python"

numpy_include=$("$env_prefix/bin/python" -c 'import numpy; print(numpy.get_include())')
"$env_prefix/bin/colcon" --log-base "$workspace/log" build --symlink-install \
    --base-paths "$tracker_repo/src/pose_tracker_msgs" \
    --build-base "$workspace/build" --install-base "$workspace/install" \
    --cmake-args \
      "-DPython_EXECUTABLE=$env_prefix/bin/python3" \
      "-DPython_INCLUDE_DIR=$env_prefix/include/python3.12" \
      "-DPython_LIBRARY=$env_prefix/lib/libpython3.12.so" \
      "-DPython_NumPy_INCLUDE_DIR=$numpy_include"

echo "Newton-ROS_humble is ready: $env_prefix"
echo "Run: source $env_prefix/setup.bash && source $workspace/install/setup.bash"

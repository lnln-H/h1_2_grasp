#!/usr/bin/env bash
# Create the simulation environment; reuse pose_tracker_ros2's built interfaces.
set -euo pipefail

repo_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
tracker_repo=${POSE_TRACKER_REPO:-/home/lnln/pose_tracker_ros2}
pixi_bin=${PIXI_BIN:-$(command -v pixi || true)}
uv_bin=${UV_BIN:-$(command -v uv || true)}
env_prefix="$repo_dir/.pixi/envs/default"
uv_cache=${UV_CACHE_DIR:-"$HOME/.cache/newton-ros-uv"}
check_only=false
if [[ "${1:-}" == --check && $# == 1 ]]; then
    check_only=true
elif (( $# != 0 )); then
    echo 'Usage: bash scripts/setup_newton_ros_humble.sh [--check]' >&2
    exit 2
fi

test -f "$tracker_repo/install/local_setup.bash" && test -d "$tracker_repo/install/pose_tracker_msgs" || {
    echo "Build pose_tracker_ros2 first; interfaces missing under $tracker_repo/install" >&2; exit 2;
}
tracker_repo=$(cd "$tracker_repo" && pwd)

export UV_CONCURRENT_DOWNLOADS=${UV_CONCURRENT_DOWNLOADS:-1}
export UV_CONCURRENT_BUILDS=${UV_CONCURRENT_BUILDS:-1}
export UV_CONCURRENT_INSTALLS=${UV_CONCURRENT_INSTALLS:-1}

cd "$repo_dir"
if [[ "$check_only" == false ]]; then
    test -n "$pixi_bin" || { echo "pixi is not on PATH" >&2; exit 2; }
    test -n "$uv_bin" || { echo "uv is not on PATH" >&2; exit 2; }
    "$pixi_bin" install --concurrent-downloads "${PIXI_CONCURRENT_DOWNLOADS:-1}" \
        --concurrent-solves "${PIXI_CONCURRENT_SOLVES:-1}"
fi

python_version=$("$env_prefix/bin/python" -c 'import sys; print(".".join(map(str, sys.version_info[:2])))')
test "$python_version" = "3.12" || { echo "Expected Python 3.12, got $python_version" >&2; exit 2; }

# Preserve RoboStack files.  An exact uv sync would delete rclpy/ros2 files
# because they are Conda-managed rather than uv-managed.
if [[ "$check_only" == false ]]; then
    UV_CACHE_DIR="$uv_cache" UV_PROJECT_ENVIRONMENT="$env_prefix" \
        "$uv_bin" sync --locked --no-editable --inexact --extra newton --extra vision \
        --python "$env_prefix/bin/python"
fi

# Check compiled type support using the simulation Python, without ROS nodes.
(
    set +u
    export POSE_TRACKER_REPO="$tracker_repo"
    source "$repo_dir/scripts/activate_newton_ros.sh"
    PYTHONDONTWRITEBYTECODE=1 "$env_prefix/bin/python" - <<'PY'
from pathlib import Path
import os
import sys
import pose_tracker_msgs
from pose_tracker_msgs.msg import ObjectMasks, TrackedObject, TrackedObjectArray
from pose_tracker_msgs.srv import AddObject, GetObjectPose, Prompt, RemoveObject
from rclpy.serialization import serialize_message, deserialize_message
from rosidl_generator_py import import_type_support

tracker = Path(os.environ['POSE_TRACKER_REPO']).resolve()
package = Path(pose_tracker_msgs.__file__).resolve()
support = Path(import_type_support('pose_tracker_msgs').__file__).resolve()
if not package.is_relative_to(tracker) or not support.is_relative_to(tracker):
    raise RuntimeError(f'Unexpected interface installation: {package}, {support}')
types = [ObjectMasks, TrackedObject, TrackedObjectArray]
for service in (AddObject, GetObjectPose, Prompt, RemoveObject):
    types.extend((service.Request, service.Response))
for message_type in types:
    value = message_type()
    if deserialize_message(serialize_message(value), message_type) != value:
        raise RuntimeError(f'Interface round trip failed: {message_type}')
from h1_2_wbc.simulation.perception.pose_tracker import PoseTrackerBridge
from experiments.newton_grasp import run
print(f'Interfaces verified: {len(types)} types; Python {sys.version.split()[0]}')
print(f'Interface package: {package}')
print(f'Type support: {support}')
PY
)

echo "Newton-ROS_humble is ready: $env_prefix"
echo "Run: export POSE_TRACKER_REPO=\"$tracker_repo\"; source \"$repo_dir/scripts/activate_newton_ros.sh\""

#!/usr/bin/env bash
# Source this file in Bash. Reuse the existing Newton RoboStack environment.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo "Use: source /home/lnln/sim/newton_h1_2_scene/deployment/bridge/activate_ros2.sh" >&2
    exit 1
fi

_humanoid_activate_ros2() {
    local workspace_dir manifest pixi_bin activation
    workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)" || return 1
    manifest="$workspace_dir/../../pixi.toml"
    pixi_bin="$(command -v pixi || true)"
    if [[ -z "$pixi_bin" ]]; then
        pixi_bin="$HOME/.pixi/bin/pixi"
    fi
    activation="$("$pixi_bin" shell-hook --manifest-path "$manifest" --shell bash --locked)" || return 1
    eval "$activation" || return 1
    # CMake must use the compiler paired with RoboStack's C++ runtime.
    # Setting CC/CXX explicitly also overrides a previously activated compiler.
    export CC="$CONDA_PREFIX/bin/x86_64-conda-linux-gnu-gcc"
    export CXX="$CONDA_PREFIX/bin/x86_64-conda-linux-gnu-g++"
    if [[ ! -x "$CC" || ! -x "$CXX" ]]; then
        echo "Missing pixi C/C++ toolchain; run pixi install --locked for $manifest" >&2
        return 1
    fi
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    echo "ROS $ROS_DISTRO activated: $CONDA_PREFIX (RMW: $RMW_IMPLEMENTATION)"
    echo "C++ compiler: $CXX"
}

if _humanoid_activate_ros2; then
    unset -f _humanoid_activate_ros2
else
    unset -f _humanoid_activate_ros2
    return 1
fi

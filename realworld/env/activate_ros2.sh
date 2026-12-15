#!/usr/bin/env bash
# Source this file in Bash. Reuse the existing Newton RoboStack environment.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo "Use: source /home/lnln/sim/newton_h1_2_scene/realworld/env/activate_ros2.sh" >&2
    exit 1
fi

_humanoid_activate_ros2() {
    local workspace_dir manifest pixi_bin activation var entry filtered
    local -a entries
    # Interactive robot shells may have already loaded the system ROS 3.10
    # environment and its old CycloneDDS overlay. Do not mix them with RoboStack.
    for var in PATH PYTHONPATH LD_LIBRARY_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH; do
        [[ -v "$var" ]] || continue
        filtered=''
        IFS=: read -r -a entries <<< "${!var}"
        for entry in "${entries[@]}"; do
            case "$entry" in
                /opt/ros/*|/home/unitree/slam_config/cyclone_go2_B2_ws/install*) continue ;;
            esac
            [[ -n "$entry" ]] && filtered="${filtered:+$filtered:}$entry"
        done
        export "$var=$filtered"
    done
    # The system ROS setup leaves this pointing at /opt/ros; RoboStack's
    # setup.sh otherwise interprets it as the prefix to source.
    unset AMENT_CURRENT_PREFIX
    workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)" || return 1
    if [[ -n "${H1_ROS_ENV:-}" ]]; then
        # Robot-side Conda environment.
        source "$H1_ROS_ENV/../../etc/profile.d/conda.sh" || return 1
        conda activate "$H1_ROS_ENV" || return 1
    else
        manifest="$workspace_dir/../../pixi.toml"
        pixi_bin="$(command -v pixi || true)"
        if [[ -z "$pixi_bin" ]]; then
            pixi_bin="$HOME/.pixi/bin/pixi"
        fi
        activation="$("$pixi_bin" shell-hook --manifest-path "$manifest" --shell bash --locked)" || return 1
        eval "$activation" || return 1
    fi
    # CMake must use the compiler paired with RoboStack's C++ runtime.
    # Setting CC/CXX explicitly also overrides a previously activated compiler.
    export CC="$CONDA_PREFIX/bin/${CONDA_TOOLCHAIN_HOST:-x86_64-conda-linux-gnu}-gcc"
    export CXX="$CONDA_PREFIX/bin/${CONDA_TOOLCHAIN_HOST:-x86_64-conda-linux-gnu}-g++"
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

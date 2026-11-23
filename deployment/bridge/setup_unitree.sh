if [ "$USER" != "unitree" ]; then
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    if [[ -n "${UNITREE_NETWORK_INTERFACE:-}" ]]; then
        if [[ ! "$UNITREE_NETWORK_INTERFACE" =~ ^[a-zA-Z0-9_.:-]+$ ]]; then
            echo "Invalid UNITREE_NETWORK_INTERFACE: $UNITREE_NETWORK_INTERFACE" >&2
            return 1
        fi
        echo "Set CycloneDDS network interface $UNITREE_NETWORK_INTERFACE; ROS environment must already be activated"
        export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces>
                                <NetworkInterface name=\"$UNITREE_NETWORK_INTERFACE\" priority=\"default\" multicast=\"default\" />
                            </Interfaces></General></Domain></CycloneDDS>"
    else
        echo "No UNITREE_NETWORK_INTERFACE set; retaining existing CYCLONEDDS_URI or CycloneDDS defaults."
    fi
fi

if [ -z "$ROS_DISTRO" ]; then
    echo "ROS_DISTRO is not set. Please source ros2"
fi

_h1_setup_bridge() {
    local script_dir project_dir bridge_workspace overlay
    script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)" || return 1
    project_dir="$(cd "$script_dir/../.." && pwd)" || return 1
    bridge_workspace="${H1_BRIDGE_WORKSPACE:-$project_dir/../sairol_ws}"
    source "$bridge_workspace/install/local_setup.bash" || return 1
    overlay="$project_dir/outputs/bridge_ws/install/local_setup.bash"
    if [[ -f "$overlay" ]]; then
        source "$overlay" || return 1
        echo "Loaded project bridge overlay: $project_dir/outputs/bridge_ws"
    else
        echo "Loaded existing bridge install: $bridge_workspace/install"
    fi
    # Prefer this project's visualization over the original bridge's package.
    export PYTHONPATH="$project_dir/visualization:$project_dir/src:$project_dir${PYTHONPATH:+:$PYTHONPATH}"
}
if _h1_setup_bridge; then
    unset -f _h1_setup_bridge
else
    unset -f _h1_setup_bridge
    return 1
fi

#!/usr/bin/env bash
# Compatibility entry point; use connect_robot.sh with H1_ROBOT_SSH.
set -euo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$script_dir/connect_robot.sh" "$@"

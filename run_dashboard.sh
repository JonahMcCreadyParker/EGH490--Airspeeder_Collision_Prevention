#!/usr/bin/env bash
set -euo pipefail
WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/development/px4_ros2_ws/install/setup.bash"
set -u
exec /usr/bin/python3 "$WORKSPACE/scripts/run_dashboard.py" "$@"

#!/usr/bin/env bash
set -euo pipefail
WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# No PX4 overlay, DDS Agent, Gazebo or flight controller is needed for replay.
set +u
source /opt/ros/jazzy/setup.bash
set -u
exec /usr/bin/python3 "$WORKSPACE/scripts/race_replay_view.py" "$@"

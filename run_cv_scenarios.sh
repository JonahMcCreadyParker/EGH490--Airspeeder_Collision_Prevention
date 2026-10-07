#!/usr/bin/env bash

# Resolve the workspace from this script's location.
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)" || exit 1

scenario_names=(
  "Head-on conflict"
  "Offset near-miss"
  "Crossing conflict"
  "Crossing with different arrival times"
  "Overtaking with clearance"
  "Vertical clearance"
  "Parallel flight at equal speeds"
  "Original Bend baseline"
  "Straight-line acceleration (CV baseline)"
)

world_files=(
  "bend_head_on.sdf"
  "bend_near_miss.sdf"
  "bend_crossing_conflict.sdf"
  "bend_crossing_clear.sdf"
  "bend_overtaking_clear.sdf"
  "bend_vertical_clear.sdf"
  "bend_parallel_equal_speed.sdf"
  "bend_track.sdf"
  "bend_straight_acceleration.sdf"
)

# Display each scenario beside its selection number.
printf '\nAirspeeder CV scenario selection\n\n'

for i in "${!scenario_names[@]}"; do
  printf '  %d. %s\n' "$((i + 1))" "${scenario_names[$i]}"
done

printf '  0. Exit\n\n'

# Keep prompting until a valid, available scenario is selected.
while true; do
  if ! read -r -p 'Select a scenario [1]: ' selection; then
    printf '\n'
    exit 0
  fi

  # Pressing Enter selects scenario 1.
  selection="${selection:-1}"

  case "$selection" in
    0|q|Q)
      exit 0
      ;;
    [1-9])
      index=$((selection - 1))
      world_path="$workspace_dir/simulation/worlds/${world_files[$index]}"

      if [[ ! -f "$world_path" ]]; then
        printf '\nWorld file not found: %s\n' "$world_path"
        printf 'Choose another scenario.\n\n'
        continue
      fi

      break
      ;;
    *)
      printf 'Enter a number from 1 to 9, or 0 to exit.\n'
      ;;
  esac
done

# Check and source the ROS environment.
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  printf 'ROS 2 Jazzy setup file was not found. Run in Ubuntu/WSL.\n' >&2
  exit 1
fi

if [[ ! -f "$workspace_dir/install/setup.bash" ]]; then
  printf 'Workspace setup file was not found. Build the workspace first.\n' >&2
  exit 1
fi

cd -- "$workspace_dir" || exit 1
source /opt/ros/jazzy/setup.bash || exit 1
source "$workspace_dir/install/setup.bash" || exit 1

printf '\nStarting: %s\n' "${scenario_names[$index]}"
printf 'World: %s\n\n' "$world_path"

# Only menu option 9 enables the command bridge and acceleration controller.
enable_acceleration=false
record_prediction_errors=false
evaluation_start=0.0
evaluation_end=0.0
if [[ "$selection" == 9 ]]; then
  enable_acceleration=true
  record_prediction_errors=true
  evaluation_start=2.0
  evaluation_end=6.0
fi

# The shared launch file handles Gazebo, the GUI and the ROS nodes.
exec ros2 launch airspeeder_core two_vehicle_cv_sim.launch.py \
  "world:=$world_path" \
  "enable_acceleration:=$enable_acceleration" \
  "record_prediction_errors:=$record_prediction_errors" \
  "evaluation_start:=$evaluation_start" \
  "evaluation_end:=$evaluation_end" \
  "scenario_name:=${scenario_names[$index]}"

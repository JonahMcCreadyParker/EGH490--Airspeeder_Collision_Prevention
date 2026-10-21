# Airspeeder Thesis Development

ROS 2 and Gazebo development workspace for an Airspeeder thesis project focused on short-horizon trajectory prediction and collision-risk warning for high-speed eVTOL racing vehicles.

## Current Development Environment

- Windows 10 Pro
- WSL 2
- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- Gazebo Harmonic
- Python 3.12
- Git / GitHub
- VS Code with WSL integration

## Project Structure

```text
airspeeder_ws/
├── simulation/
│   └── worlds/
│       └── simple_vehicle.sdf
│
├── src/
│   ├── airspeeder_core/
│   └── airspeeder_interfaces/
│
├── build/
├── install/
└── log/

```

## PX4 Bend race

Run `./run_px4_scenarios.sh` inside Ubuntu and choose **4** for the two-X500 race. Option **3** retains the single-vehicle lap. This uses the existing PX4 v1.16 build, ROS Jazzy messages, one DDS Agent and Gazebo Harmonic with OGRE. Both vehicles climb over separate pads, wait until both are ready, race the common route, then land on their own pads. The follower approaches the start while the leader accelerates gently.

The leader has a 23 m/s plan cap; the follower has 25 m/s of headroom. Measured progress around the shared centreline controls the follower, rather than chasing the leader's XYZ position. The requested gap varies from 6 to 22 m over 60 s. A deterministic route-normal offset varies smoothly by up to 1 m over a 900 m wavelength, tapering to zero near the start and finish. The leader eases its pace when needed to let the follower regain the gap. A separate measured-distance pacing cap reduces closing speed near 6 m. During the last 300 m the gap opens toward at least 20 m, and the follower waits until the leader has descended 12 m below race altitude before finishing its approach to the shared finish point. Curvature limits, tracking slowdowns and acceleration limits can prevent exact gap following; the requested gap is not a separation guarantee.

Startup settings are editable with environment variables:

| Variable | Default | Meaning |
|---|---:|---|
| `BEND_RACE_GAP_M` | 14 | Mean along-track gap in metres |
| `BEND_RACE_GAP_AMPLITUDE_M` | 8 | Sinusoidal gap amplitude in metres |
| `BEND_RACE_GAP_PERIOD_S` | 60 | Gap cycle period in simulation seconds |
| `BEND_RACE_LATERAL_OFFSET_M` | 1 | Maximum follower offset, supported range 0–1 m |
| `BEND_RACE_WAYPOINT_RADIUS_M` | 3 | Measured 3D guide acceptance radius, 2.5–5 m |

For example, use `BEND_RACE_GAP_AMPLITUDE_M=0 BEND_RACE_LATERAL_OFFSET_M=0 ./run_px4_scenarios.sh` for a fixed-gap, common-line scenario. The gap minimum must remain at least 6 m and the period at least 30 s. `BEND_SCENARIO=4 BEND_DETACHED=1 ./run_px4_scenarios.sh` starts without an interactive menu or attachment. Attach with `tmux -L airspeeder_px4 attach -t airspeeder_px4`.

PX4 systems 1 and 2 publish under `/vehicle_1/fmu` and `/vehicle_2/fmu`. Commands use separate source identities and each vehicle's reported target system. Each estimator has its own geographic origin; relative logs convert positions into the same Gazebo world frame. Race PX4 parameter/log directories are isolated under `~/.ros/airspeeder/px4_race/instance_0` and `instance_1`. Simulated magnetometer offsets are reset at race startup without disabling preflight checks or changing the single-vehicle parameter store.

Per-vehicle logs remain under `~/.ros/airspeeder/px4_laps/`. A sibling `race_<leader-run-id>` folder contains `relative.csv` and `summary.json`, including links to both flight logs. After the flight, run `/usr/bin/python3 scripts/analyze_bend_race.py <race-folder>` to produce `race_metrics.json`, `race_diagnostics.png` and the individual speed reports. These include lap time, maximum cross-track/reference errors, minimum interior speed, ordered waypoint checks, gap, relative speed and minimum separation. All measurements use PX4 estimates, not Gazebo ground truth. In race flight logs, `tracking_factor` includes both pacing and the error-dependent slowdown. The relative log's `desired_gap_m` shows the periodic race target; finish clearance can increase the effective target.

The controller retains timestamp/reset checks, mode override, tracking limits and landing behaviour. Missing relative telemetry or measured separation below 3.5 m stops the race and requests Land only for aircraft still controlled in armed Offboard mode. This is an emergency guard, not an avoidance planner. A pilot mode change stops that vehicle's automatic control and ends the other vehicle's race. Ctrl+C in the Route window requests landing; wait for landing/disarming before `./run_px4_scenarios.sh stop`, which terminates the simulation processes.

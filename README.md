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

### Live single-window dashboard

Run `./run_dashboard.sh` inside Ubuntu for the native Qt **Race Observatory**. It builds the small GUI/camera components using the installed libraries, then starts the complete two-vehicle race in one window: embedded RViz track/envelope panes, vehicle 1/2 first-person or external-follow camera selection, live vehicle telemetry, layered CV/CA risk, race progress, connection/event tabs, and delayed live prediction-error scoring.

Normal single-window startup:

```bash
./run_dashboard.sh
```

Gazebo runs as a server with OGRE camera rendering. The DDS Agent, clock bridge, both PX4 instances and race controller run in the background. A local heartbeat-only MAVLink helper supplies ground-station presence without opening QGroundControl. No tmux, Gazebo GUI, QGC or standalone RViz window is launched. The race starts automatically after readiness checks; close the dashboard to request landing through the existing race controller and wait for both vehicles to disarm before its owned services stop. Startup/shutdown state and service logs appear under **Connections**, with logs in `~/.ros/airspeeder/dashboard_runs/`. An existing simulation is detected and left alone.

To monitor a race launched through the existing tmux workflow instead:

```bash
./run_dashboard.sh --build-only
BEND_DASHBOARD_CAMERAS=1 ./run_px4_scenarios.sh
# Choose option 4; then, in another terminal:
./run_dashboard.sh --attach --skip-build
```

Camera support generates a local server configuration from the existing PX4 server configuration, preserves its systems, selects **OGRE** for sensor rendering, and adds three camera-only spectator models (640×360 at 10 Hz). Forward cameras follow each aircraft's actual pose; the external image recreates the current vehicle-1 follow offset (-4.46, -4.46, +6 m) in a streamed camera. Camera models have no aircraft collision/mass/control modifications. In the tmux workflow, this optional instrumentation requires a simulation restart; omitting its flag retains ordinary race startup and telemetry/risk monitoring with an unavailable image panel.

Only the selected camera is bridged into ROS; changing the selector switches that image bridge instead of streaming all three views simultaneously. The camera header reports delivered frame rate, resolution and source time. One dashboard instance is permitted at a time to prevent competing observers/controls. In `--attach` mode, closing it cleans up only its observer and image bridge, while the external race continues. `--build-only` prepares binaries without starting a simulation; `--skip-build` reuses them.

The observer reads namespaced PX4 estimates and converts each estimator's geographic origin to the existing common Gazebo world frame. It applies source-time, estimator validity/reset, clock-progress and inter-vehicle timestamp guards before risk calculations. Causal position history drives the same CV/CA and layered-envelope functions used by replay. Missing or stale data clears risk output. Display frame transforms and observation topics are separate from flight commands. Managed startup/shutdown delegates flight and landing to the existing race controller.

**Vehicles** shows measured world position/velocity, speed, sample time and current mode/arming state. **Risk & layers** shows CPA/TCPA (future and the displayed 2 s window), separation/closure, dimensions, normalized clearances, entry times and layer occupancy. **Race** consumes the controller's read-only `/airspeeder/race/metrics` feed: phase, sampled lap elapsed time, reference/cross-track extrema, minimum sampled interior speed (excluding the first/last 120 m of planned progress), and ordered waypoint results. These race settings/progress fields never enter the research risk calculation. Final log analysis remains authoritative for completed-run flight metrics.

**Prediction error** scores both CV and CA forecasts at 0.5/1/1.5/2 s only when later PX4 observations arrive, showing matched count, position-norm RMSE/P95/maximum separately for each vehicle and model. It uses the existing timestamp matcher, rejects long interpolation gaps, and restarts statistics on clock/estimator resets. These are errors against measured PX4 estimates, not independent physical ground truth. The dashboard remains live-only; its timestamped observation interfaces leave integrated video/telemetry replay for a subsequent stage. The existing standalone RViz recorded-race viewer remains available.

The inner/middle sliders change both live envelope views immediately, retaining the 100% outer envelope and common metre scale. The **Layers** checkbox, **Reset 25 / 50** and **Save defaults** controls preserve the standalone viewer's layer visibility/reset/persistence functions. Save updates only layer fractions/visibility in the selected settings JSON. Defaults remain the explicitly experimental values in `simulation/replay/risk_view.json`. Layer colors are geometry identifiers; red outer outlines indicate predicted boundary entry, not a calibrated Normal/Caution/Warning policy.

### Telemetry replay for predictor and risk research

#### RViz recorded-race viewer

From the Ubuntu workspace run:

```bash
./run_race_replay.sh
```

This selects the latest completed race recording and opens two top-down RViz windows plus a playback/metrics control window. It starts paused: press **Play**, choose playback speed, drag the timeline to seek backward/forward, or select **CV / CA**. Both RViz views share the selected recorded timestamp and predictor. Close the playback window to clean up both RViz processes. ROS Jazzy, RViz, NumPy, PyYAML and PyQt5 are used from the existing environment; PX4, Gazebo, the DDS Agent and a workspace rebuild are not required.

The track view shows dim complete recorded lap traces, bright observed trails up to the replay time, measured positions, white forecast paths and heading envelopes in the common world frame. The complete lap traces provide display context only. This is a top-down telemetry map, not a rendered track mesh. Its aircraft arrows are enlarged position glyphs. The second view shows two stationary, forward-up X500 footprints and their pair-clearance envelopes side by side on the same fixed metre scale, with a 1 m grid and 2 m rulers. It reports semi-axes, normalized clearance, entry time, breach duration and heading fallback for each vehicle. The simplified footprints use the existing X500 motor locations (±0.174 m) and rotor collision-box length (0.27923 m) for visual scale; this geometry is never used to tune the envelope.

The control window and track view show separation, future and 2 s-window CV CPA/T_CPA, spherical minimum clearances and heading-envelope entry. Red means predicted boundary entry under the selected experimental model, not a calibrated pilot warning. CV and CA share the same causal velocity inputs, so their issue envelope dimensions can match even when forecast paths, entry times and breach colors differ. Recorded PX4 estimates remain the observed reference.

The envelope has three nested regions, initially **0–25%**, **25–50%**, and **50–100%** of its radial extent. Fractions scale all three semi-axes (including forecast uncertainty inflation); these are distances from the centre, not percentages of volume or successive region thicknesses. Both RViz views show non-overlapping shaded projected bands: pink inner, gold middle and green outer. The outer boundary remains the original 100% dynamic envelope. Band colours are geometric identifiers and are not assigned Normal/Caution/Warning meanings.

Use the playback window's **Inner boundary** and **Middle boundary** sliders to change the two internal boundaries in 1% steps, for example 30% and 60%. Boundaries stay ordered (`0 < inner < middle < 100%`), and both views and metrics update while paused or playing without changing the aircraft footprints, forecast paths, outer envelope or common display scale. **Show filled layers** hides/shows the layer shading and internal boundaries in both views. **Reset to 25% / 50%** restores the original boundaries. **Save layer defaults** writes just the layer fractions/visibility into the selected settings JSON, preserving other settings; slider changes otherwise apply only to the current session.

Per-vehicle metrics show the estimated current region, each cumulative boundary's predicted entry time, and time spent in each disjoint region over the 2 s forecast. Entry at 50%, for example, means entry anywhere inside the middle boundary (including the inner region); region duration subtracts time inside the inner boundary so occupancy is not double-counted. Regions and their metrics use the full 3D envelope, whereas RViz displays a top-down projection. The `layer_fractions` and `show_layers` settings default to `[0.25, 0.5, 1.0]` and `true`.

Settings are in `simulation/replay/risk_view.json`. The included 4 m combined pair margins, 0.5 s response allowance and zero uncertainty growth repeat the earlier experimental replay inputs; they are not selected operational safety limits. Edit this file and restart to change them. To select a recording, settings file, starting time or predictor:

```bash
./run_race_replay.sh --race ~/.ros/airspeeder/px4_laps/race_<run-id> --model CA --start-offset 60
./run_race_replay.sh --settings /absolute/path/to/risk_view.json
```

Only the interval with shared causal history and 2 s of subsequent observations is replayed. Missing/gapped telemetry clears forecasts/envelopes and displays an unavailable message. Playback uses wall time and recorded-time labels, publishes only `/race_replay/track`, `/race_replay/envelopes` and static display-frame transforms, and does not publish `/clock` or flight commands. Paused snapshots remain available to RViz subscribers started later. Fixed comparison framing uses recording-wide sampled speed for layout only; prediction inputs remain causal. The viewer does not assign Normal/Caution/Warning states.

The replay now also compares a heading-aware 3D pair-displacement ellipsoid. Each aircraft supplies a horizontal motion frame from its causal estimated velocity. Combined longitudinal/lateral/vertical semi-axes grow by the absolute relative-velocity component in that frame times the experimental response allowance. This captures lateral crossings as well as longitudinal encounters. Both ownship perspectives are logged; the pair flags entry if either boundary is entered. These ellipsoids are decision boundaries for relative centre displacement, not a claimed exact combination of two aircraft shapes.

Use `--pair-lateral-clearance-m` and `--pair-vertical-clearance-m` to vary the base lateral/vertical semi-axes independently; both default to the combined pair clearance. No aircraft dimension is inferred from the simulator or race settings. Motion frames and response extents are frozen at forecast issue; optional uncertainty growth expands every axis with forecast time. Below `--heading-speed-floor-mps` (experimental default 0.5 m/s), track heading is undefined and a sphere uses the largest base semi-axis plus relative speed times response allowance. Future yaw/attitude data can support a separate body-heading comparison.

Heading results include each aircraft's issue semi-axes, heading/fallback status, first entry, breach duration and minimum normalized clearance. Zero normalized clearance is the boundary; negative values indicate predicted penetration. This is dimensionless and is not Euclidean clearance in metres or collision probability. Entry checks use swept segments in scaled coordinates; changing axes and CA curvature remain approximations at 0.05 s spacing. Tighter step-size/convergence tests and independent encounter labels remain necessary before choosing advisory thresholds.

The established race is an observed-motion dataset, independent of the research algorithms. The replay reads only each aircraft's sample timestamps and common-world measured positions from `positions.csv`. It does not read routes, reference errors, desired gaps, controller settings or flight limits. These PX4 estimates are a simulation reference, not independent physical ground truth or a claim of realistic Airspeeder dynamics.

Run `/usr/bin/python3 scripts/replay_risk_baseline.py <vehicle-1-positions.csv> <vehicle-2-positions.csv> --pair-clearance-m <metres> --response-s <seconds> --output <research-output-folder>`. Outputs contain input/source hashes, settings, CV/CA error statistics for each vehicle at 0.5, 1, 1.5 and 2 seconds, per-forecast risk metrics and risk-stage timing. Future observations are used only for error scoring. A causal quadratic fit over the preceding 0.5 s supplies the same position/velocity/acceleration estimate to both models; this estimation method and window remain experimental. CV retains velocity; CA also retains acceleration. Interpolation never extrapolates or bridges gaps over 0.15 s. The analysis samples forecasts every 0.5 s; these windows overlap and are not independent trials.

Two explicit envelope baselines are compared: a fixed combined pair-separation sphere, and a dynamic sphere with radius `pair_clearance + max(0, closing_speed) * response_s + forecast_time * uncertainty_growth_mps`. The closing-speed term represents distance consumed during an assumed response allowance; the optional growth term represents an experimental error allowance. Neither is a verified pilot-response or confidence bound. The pair clearance includes both aircraft's protected sizes/margins once; it must be chosen independently of the race gap and later justified against vehicle dimensions and sensitivity experiments. It is required on the command line, as is the response allowance. Uncertainty growth defaults to zero pending calibration on separate data.

Each forecast reports the unchanged CV CPA/T_CPA baseline, minimum envelope clearance, first entry time and breach duration. A breach indicates a predicted crossing of the selected experimental boundary, not collision probability. CV and CA paths are checked as continuous linear segments at 0.05 s spacing (an approximation for CA). No advisory thresholds, probability calibration or control commands are introduced by replay. Calibrated uncertainty and warning-state persistence remain subsequent comparisons. Warning parameters require labelled encounter validation; an ordinary lap cannot establish missed-conflict or unnecessary-warning rates. Future observations, independently specified vehicle geometry and held-out encounters must supply that evaluation.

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

The race also logs the existing constant-velocity CPA/T_CPA baseline for the vehicle 1/2 pair. These symmetric pair metrics apply to both vehicles. Positions and velocities are converted into the common world frame and aligned to the later PX4 sample timestamp. `relative.csv` includes `cpa_timestamp_us`, `raw_tcpa_s`, future-only `tcpa_s` / `dcpa_m`, and `window_tcpa_s` / `window_dcpa_m` for a 3 s horizon. Negligible relative motion leaves raw TCPA empty and uses zero for future TCPA. The Route console reports the baseline once per simulation second. These are predictions from measured estimates, not measured future closest approaches or avoidance commands.

The controller retains timestamp/reset checks, mode override, tracking limits and landing behaviour. Missing relative telemetry or measured separation below 3.5 m stops the race and requests Land only for aircraft still controlled in armed Offboard mode. This is an emergency guard, not an avoidance planner. A pilot mode change stops that vehicle's automatic control and ends the other vehicle's race. Ctrl+C in the Route window requests landing; wait for landing/disarming before `./run_px4_scenarios.sh stop`, which terminates the simulation processes.

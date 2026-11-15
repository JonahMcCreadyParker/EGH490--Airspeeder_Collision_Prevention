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

### Single-window dashboard — recorded rendering or live SITL

Run `./run_dashboard.sh` inside Ubuntu for the native Qt **Race Observatory**. The default is now **recorded race replay with fresh Gazebo camera rendering**, using the latest completed race. The single window contains embedded RViz track/envelope panes, vehicle 1/2 first-person or external-follow camera selection, recorded positions/velocities, layered CV/CA/CT risk, original-run results, connections and delayed causal prediction-error scoring. It does not play recorded video.

The top-down pane shows a muted 15 m-wide band around the route guides behind the coloured vehicle trails; this is schematic context, not surveyed road boundaries. Startup fits the full route and recorded paths to the actual pane with a small margin, keeping north up. **Fit lap** restores that framing after manual panning/zooming or resizing the pane.

Normal replay startup:

```bash
./run_dashboard.sh
# Select a particular completed recording:
./run_dashboard.sh --race ~/.ros/airspeeder/px4_laps/race_<run-id>
# The existing live simulation remains available explicitly:
./run_dashboard.sh --mode live
```

Replay starts only a headless OGRE Gazebo server and replay bridge. A native pose player moves static, visual-only copies of the existing X500 meshes using timestamped recorded world positions; no PX4, DDS Agent, ground-station heartbeat, motor/sensor plugins or physics system runs. Camera frames are newly rendered at the requested rate. **Pause / Play**, **Restart**, and the timeline slider control a single recorded cursor for camera poses, telemetry, RViz and risk. Playback is 1×, stops at the end, and closing the window stops its replay services without landing commands. Existing simulations are detected and left alone.

The shared interval comes from both `positions.csv` lap streams, allowing causal history and trimming 2 s at the end. Takeoff/landing are not present in these streams. Position interpolation affects rendering only; risk fits use recorded samples at or before the cursor. Recorded attitude/RPM are unavailable in this dataset: yaw is reconstructed from recent horizontal motion, roll/pitch stay level, and rotor dynamics are not reproduced. These images visualize measured race positions. **Recorded t** is the data cursor; camera **render t** is the independently advancing Gazebo render clock. Pausing freezes the cursor/poses and retains fresh rendering. Invalid/gapped recorded history suppresses risk; the renderer holds its last valid pose across a gap. The Race tab labels its original-run results as final recording results, not progress at the cursor. Prediction-error statistics reset on seeks/restarts; future recording samples never enter prediction inputs.

In `--mode live`, the DDS Agent, clock bridge, both PX4 instances and race controller run in the background. A local heartbeat-only MAVLink helper supplies ground-station presence without opening QGroundControl. The race starts automatically after readiness checks; closing requests landing and waits for disarming before stopping owned services. Both modes use one window without tmux, a Gazebo GUI, QGC or separate RViz windows. Service status and logs appear under **Connections**, with logs in `~/.ros/airspeeder/dashboard_runs/`.

To monitor a race launched through the existing tmux workflow instead:

```bash
./run_dashboard.sh --build-only
BEND_DASHBOARD_CAMERAS=1 ./run_px4_scenarios.sh
# Choose option 4; then, in another terminal:
./run_dashboard.sh --mode live --attach --skip-build
```

Both modes use **OGRE** and three camera-only spectator models, defaulting to **640×360 at 30 Hz** (previously 10 Hz). Live mode preserves the existing PX4 server systems; replay removes dynamics/sensor systems except camera rendering and scene broadcasting, then adds the recorded pose player. The image bridge passes source pixels without resizing or compression; the GUI fits them into its pane while preserving aspect ratio. The old standalone Gazebo viewport had a window-dependent resolution rather than a fixed native video mode. Cameras follow each model's current pose; the external view retains the vehicle-1 offset (-4.46, -4.46, +6 m). In the manual tmux workflow, camera instrumentation requires a simulation restart; omitting its flag retains ordinary live startup with an unavailable image panel.

Camera settings are startup options; restart the simulation to apply them. HD is available as an explicit trial; the lower resolution remains the default for smoother delivery:

```bash
./run_dashboard.sh --camera-width 640 --camera-height 360
# Explicit HD settings:
./run_dashboard.sh --camera-width 1280 --camera-height 720 --camera-rate 30
```

`--skip-build` also regenerates the camera configuration, so these options work without recompilation once the camera plugin has been built. For the manual tmux workflow, pass the same options to `--build-only` before launching Gazebo. Rates are per simulation second, so actual wall-clock FPS can be lower when the simulation runs slower than real time. During an existing race, measure the currently selected stream using `/usr/bin/python3 scripts/check_dashboard_video.py --seconds 30 --output /tmp/video_rate.json` from a sourced ROS terminal. This reports delivered ROS FPS, timestamp-based rate, frame intervals, resolution and simulation real-time factor; it does not measure GUI paint FPS.

Initial shared-domain trials on 22 October averaged 14.8 delivered FPS at 1280×720 and 26.0 FPS at 640×360, both requested at 30 Hz, but camera switching exposed telemetry/clock guard stops. Video now uses its own ROS domain (default **42**, configurable with `--video-domain`, which must differ from the flight domain), keeping image payloads and camera-bridge discovery out of flight/clock communications. Flight, risk and controller topics remain on their existing domain. The GUI keeps only the newest queued image and polls at 15 ms. No timestamp limits or flight parameters were relaxed. A subsequent isolated-video 45 s lap sample averaged 21.9 delivered FPS at 640×360 with roughly 1.0 simulation real-time factor. These are machine/workload-specific measurements, not guaranteed frame rates or GUI paint-FPS measurements. Both diagnostic scripts accept `--video-domain` for nondefault video setups.

A fresh-render replay trial at the same 640×360 / 30 Hz settings averaged 19.9 delivered FPS over 44.6 s; a subsequent 19.8 s sample averaged 17.9 FPS, both with roughly 1.0 timeline real-time factor. These are different runs/segments from the earlier 21.9 FPS live sample, so this is not a controlled performance comparison, but it does not show an improvement from removing PX4/physics. Rendering, image transfer, RViz and research calculations still run. In replay the FPS probe's real-time-factor field measures recorded cursor progression; the render clock keeps advancing even while the cursor is paused.

Opt-in playback integration check: `/usr/bin/python3 scripts/check_dashboard_replay.py --output /tmp/replay_check.json`. It pauses, seeks, checks Gazebo poses against recorded positions, checks changing images/CA risk/end auto-pause, restarts playback, and confirms no flight processes are running. Native pose/timeline checks run with `ctest --test-dir build/airspeeder_dashboard --output-on-failure`.

Only the selected camera is bridged into ROS; changing the selector switches that image bridge instead of streaming all three views simultaneously. The camera header reports delivered frame rate, resolution and source time. One dashboard instance is permitted at a time to prevent competing observers/controls. In `--attach` mode, closing it cleans up only its observer and image bridge, while the external race continues. `--build-only` prepares binaries without starting a simulation; `--skip-build` reuses them.

The live-mode observer reads namespaced PX4 estimates and converts each estimator's geographic origin to the existing common Gazebo world frame. It applies source-time, estimator validity/reset, clock-progress and inter-vehicle timestamp guards before risk calculations. Causal position history drives the same CV/CA/CT and layered-envelope functions used by recorded mode. Missing or stale data clears risk output. Replay reads world-position files directly and never publishes synthetic PX4 messages. Live startup/shutdown delegates flight and landing to the existing race controller.

**Vehicles** shows measured world position/velocity, speed, sample time and current mode/arming state. **Risk & layers** shows CPA/TCPA (future and the displayed 2 s window), separation/closure, dimensions, normalized clearances, entry times and layer occupancy. **Race** consumes the controller's read-only `/airspeeder/race/metrics` feed: phase, sampled lap elapsed time, reference/cross-track extrema, minimum sampled interior speed (excluding the first/last 120 m of planned progress), and ordered waypoint results. These race settings/progress fields never enter the research risk calculation. Final log analysis remains authoritative for completed-run flight metrics.

**Prediction error** scores CV, CA and CT forecasts at 0.5/1/1.5/2 s only when later source observations arrive (live PX4 or recorded telemetry), showing matched count, position-norm RMSE/P95/maximum separately for each vehicle and model. It uses the existing timestamp matcher, rejects long interpolation gaps, and restarts statistics on clock/estimator resets or replay seeks/restarts. These are errors against measured PX4 estimates, not independent physical ground truth. Integrated recorded-video playback is not implemented. The existing standalone RViz recorded-race viewer remains available.

The inner/middle sliders change both live envelope views immediately, retaining the 100% outer envelope and common metre scale. The **Layers** checkbox, **Reset 25 / 50** and **Save defaults** controls preserve the standalone viewer's layer visibility/reset/persistence functions. Save updates only layer fractions/visibility in the selected settings JSON. Defaults remain the explicitly experimental values in `simulation/replay/risk_view.json`. Layer colors are geometry identifiers; red outer outlines indicate predicted boundary entry, not a calibrated Normal/Caution/Warning policy.

### Telemetry replay for predictor and risk research

#### RViz recorded-race viewer

From the Ubuntu workspace run:

```bash
./run_race_replay.sh
```

This selects the latest completed race recording and opens two top-down RViz windows plus a playback/metrics control window. It starts paused: press **Play**, choose playback speed, drag the timeline to seek backward/forward, or select **CV / CA**. Both RViz views share the selected recorded timestamp and predictor. Close the playback window to clean up both RViz processes. ROS Jazzy, RViz, NumPy, PyYAML and PyQt5 are used from the existing environment; PX4, Gazebo, the DDS Agent and a workspace rebuild are not required.

The track view shows dim complete recorded lap traces, bright observed trails up to the replay time, measured positions, white forecast paths and heading envelopes in the common world frame. The complete lap traces provide display context only. This is a top-down telemetry map, not a rendered track mesh. Its aircraft arrows are enlarged position glyphs. The second view shows two stationary, forward-up X500 footprints and their pair-clearance envelopes side by side on the same fixed metre scale, with a 1 m grid and 2 m rulers. It reports semi-axes, normalized clearance, entry time, breach duration and heading fallback for each vehicle. The simplified footprints use the existing X500 motor locations (±0.174 m) and rotor collision-box length (0.27923 m) for visual scale; this geometry is never used to tune the envelope.

The control window and track view show separation, future and 2 s-window CV CPA/T_CPA, spherical minimum clearances and heading-envelope entry. Red means predicted boundary entry under the selected experimental model, not a calibrated pilot warning. CV, CA and CT share the same causal velocity inputs, so their issue envelope dimensions can match even when forecast paths, entry times and breach colors differ. Recorded PX4 estimates remain the observed reference.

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

Heading results include each aircraft's issue semi-axes, heading/fallback status, first entry, breach duration and minimum normalized clearance. Zero normalized clearance is the boundary; negative values indicate predicted penetration. This is dimensionless and is not Euclidean clearance in metres or collision probability. Entry checks use swept segments in scaled coordinates; changing axes and CA/CT curvature remain approximations at 0.05 s spacing. Tighter step-size/convergence tests and independent encounter labels remain necessary before choosing advisory thresholds.

The established race is an observed-motion dataset, independent of the research algorithms. The replay reads only each aircraft's sample timestamps and common-world measured positions from `positions.csv`. It does not read routes, reference errors, desired gaps, controller settings or flight limits. These PX4 estimates are a simulation reference, not independent physical ground truth or a claim of realistic Airspeeder dynamics.

The GUI and standalone replay offer **CV, CA and CT**. All three are scored against later observations at 0.5, 1, 1.5 and 2 seconds (24 rows across two vehicles), using the same causal position/velocity/acceleration fit. CT holds horizontal speed and signed turn rate constant and uses vertical constant velocity. Its rate is `(vx*ay-vy*ax)/(vx*vx+vy*vy)` in rad/s, positive counterclockwise in world XY. It excludes tangential acceleration, uses stable sinc equations near zero turn, and falls back to CV below 0.5 m/s horizontal speed. This experimental estimator guard is defined separately in `scripts/risk_baseline.py`; it is not a flight-controller parameter or a calibrated confidence threshold. No turn-rate cap is inferred from race dynamics. The deterministic transition follows the [standard constant-turn model](https://www.mathworks.com/help/fusion/ug/motion-model-state-and-process-noise.html); this implementation does not add an EKF, IMM or stochastic process model.

For presentation/report figures, run the standalone Python analysis below inside Ubuntu (no ROS, GUI or simulation required):

```bash
/usr/bin/python3 scripts/plot_prediction_errors.py --output ~/.ros/airspeeder/prediction_figures
# Optional: --race /absolute/path/to/race_<run-id> --horizons 1 2 --color-max-m 5 --formats png pdf svg
```

The same script now builds a presentation evidence pack: 22 figure families on the current complete recording, including the original heat maps, horizon-error curves, empirical error distributions, error-versus-speed scatter, low/high turn-rate RMSE, signed motion-frame errors, filtered-model controls versus IMM, example forecasts, IMM weights, recorded flight/tracking/waypoint evidence, 2 s CV CPA/TCPA, envelope extent histories, raw-versus-retained entry windows and matched-scale shape snapshots. It exports PNG/PDF by default; add `--formats png pdf svg` for all formats. No simulation is required to regenerate the plots.

Open `index.html` in the output folder to browse the figures and read `PRESENTATION_GUIDE.md` for slide discussion points, recording-specific footage timestamps and claim limitations. Supporting CSVs include `prediction_metrics.csv`, `turn_group_metrics.csv`, `flight_metrics.csv`, `risk_timeline.csv`, `envelope_extents.csv` and `video_cues.csv`; the `risk_analysis/` subfolder retains the complete existing risk report. `artifact_manifest.json` hashes artifacts generated during that run. Source/input hashes, Git revision/dirty status and software versions are retained in the summary. Local native GUI screenshots can be collected separately; they are not manufactured from plot data.

Use `--risk-settings simulation/replay/risk_view.json` to specify envelope settings, `--turn-threshold-deg-s 3` for the descriptive low/high turning proxy, or `--prediction-only` to skip the pair-risk stage. Horizontal signed errors and turn groups omit undefined course below the predictor speed floor. No missing flight/waypoint logs are inferred; unavailable metrics are explicitly listed. Optional controller logs supply presentation context only and never enter prediction. Per-vehicle prediction intervals differ from the shared pair-risk interval. The risk stage retains its explicit 2 s horizon regardless of requested prediction-plot horizons. Forecast-window counts are overlapping observations, not independent conflicts or collision events. No held-out performance or calibrated warning claim follows from these descriptive figures.

The default selects the latest completed race and exports one top-down error map per horizon (0.5/1/1.5/2 seconds), comparing CV/CA/CT/**IMM** in four columns and the two vehicles in rows. Colour represents the 3D position-error norm at the forecast target time, placed at the observed forecast-issue location. Green means smaller error and red larger error, without assigning a safety or accuracy pass/fail threshold. One shared scale spans every model, vehicle and horizon; its default maximum is the pooled 99th percentile. Larger errors saturate visually but remain intact in statistics and time plots. Use a fixed `--color-max-m` when comparing separate recordings. Grey background is recorded lap context; unscored portions do not imply zero error.

For the simplified **Vehicle 1 / 2-second presentation subset**, replot an existing full pack without rerunning predictors:

```bash
/usr/bin/python3 scripts/plot_vehicle1_presentation.py \
  --input ~/.ros/airspeeder/presentation_evidence_my_run \
  --output ~/.ros/airspeeder/presentation_vehicle1_2s
```

The separate script exports seven figures in PNG/PDF/SVG and an `index.html` gallery. `accuracy_at_2s` replaces the multi-horizon curves with RMSE/P95 bars. Forecast examples show only 2-second endpoints, selected by motion rather than error. CT envelope snapshots display Vehicle 1 only, retaining the original pair context and shaping settings (not changing those allowances to 2 seconds). `analysis_summary.json` records selection, numerical results and input hashes. Original plots and prediction settings are unchanged. The source pack and its recorded Vehicle 1 `positions.csv` must remain available.

The dashboard now offers **Envelope → Directional motion / Symmetric baseline**, independently of the CV/CA/CT predictor selector. Defaults in `simulation/replay/risk_view.json` select the directional model with `forward_time_s=0.5` and `rear_time_s=0.1`. The original symmetric relative-velocity envelope and explicit CV CPA/TCPA remain available. IMM remains an offline-analysis model.

The directional model in `scripts/directional_envelope.py` is a six-radius, piecewise-ellipsoid **pair-displacement decision boundary**, not an individual protected aircraft volume. In each vehicle's horizontal motion frame, front extent is the base longitudinal margin plus its own maximum predicted forward excursion over the forward allowance; rear extent is base plus horizontal speed times the rear allowance. Left/right margins use their own lateral look-ahead; up/down margins use the forward allowance. For straight level CV motion at 20 m/s with a 4 m base, this gives 14 m front, 6 m rear and 4 m each side. A CT-predicted left turn expands the left margin, rather than expanding both sides from another vehicle's sideways velocity. CV predicts no turn-side expansion; CA/CT produce different extents according to their own forecasts.

The region satisfies `(x/directional_x_radius)^2 + (y/directional_y_radius)^2 + (z/directional_z_radius)^2 <= 1`, selecting positive/negative radii by coordinate sign. Every outer radius retains its configured base margin. Nested 25/50/100% layers scale all six radii about the vehicle; current-region and swept-entry calculations use the same shape as the rendered boundary. Forward/up and lateral directions in the fixed comparison pane follow motion, with forward displayed upward. Full telemetry-derived course frames and geometry evolve along the forecast when checking future entries; no future observations enter the prediction. Below the heading speed floor the model uses an isotropic fallback rather than inventing a forward axis.

Lateral shaping has independent settings: `lateral_time_s=1.0`, `lateral_uncertainty_m=[0.0,0.0]` (left/right extra combined pair margins) and `lateral_release_s=1.0`. The separate 1 s lateral horizon and release constant are untuned research settings, not flight-dynamics limits. Signed lateral excursion expands only the corresponding side: CA/CT can anticipate turns; CV continues to forecast straight motion. The uncertainty margins may be edited for sensitivity studies, but default to zero until calibrated from held-out signed lateral prediction errors. These explicit distances are not confidence intervals or online error estimates.

Lateral expansion is immediate; contraction uses a causal exponential peak/release in observation time. The retained excess on each side is `max(raw_excess_now, previous_retained_excess * exp(-dt/release_s))`, above the base margin. No wall-time decay occurs while paused. At future offsets the retained component decays with the same constant and is combined with the raw forecast by taking the larger margin. Thus visual and risk geometry use identical extents, never smaller than raw geometry at prediction samples. Stationary fallback stays isotropic. Missing/stale observations, backward seeks, model/geometry changes and observation gaps over `lateral_smoothing_max_gap_s=0.75` clear retention; gaps and seeks must rebuild causal history. Setting the release constant to zero disables retention. Retention is evaluated at forecast issue cadence, so brief peaks between issued samples can be missed.

Both raw and retained extents and entry times are exported. The Risk & layers tab reports lateral look-ahead, uncertainty settings, release time and retained left/right margins. Offline analysis adds `--lateral-time-s`, `--lateral-uncertainty-m LEFT RIGHT`, `--lateral-release-s` and `--lateral-smoothing-max-gap-s`; `lateral_smoothing_effect` reports earlier/additional versus delayed/lost entries and the maximum retained margin for each predictor. Samplewise containment does not remove the need to check entry-time discretisation error when rotating shapes are interpolated. The symmetric baseline, minimum outer margins and 25/50/100% layer definitions are retained.

This first revision biases the shape toward predicted movement; it is an asymmetric ellipsoid approximation, **not an exact curved swept corridor**. It uses ground-track course and position-derived dynamics, not measured roll/pitch/body yaw. Attitude-based vehicle geometry requires additional recorded observations. Pair risk retains the existing either-ownship-boundary entry rule, with combined pair margins counted once. These allowances are independent experimental parameters, not stopping-distance guarantees, collision probabilities or calibrated advisory thresholds. Fast close-following vehicles can therefore cross the forward boundary even with little relative speed; that is an anticipatory boundary crossing, not a collision label.

The offline `replay_risk_baseline.py` report now includes both `heading_aware` (original symmetric) and `directional` metrics for each CV/CA/CT forecast, preserving fixed/dynamic sphere results. Use `--forward-time-s` and `--rear-time-s` for sensitivity studies (0 <= rear <= forward). Rotating/changing asymmetric shapes are checked as piecewise-linear paths in scaled coordinates at the reported 0.05 s step; entry times and normalized clearances are approximations requiring convergence checks. Forecast time remains aligned between vehicles; no lap route, race gap or controller limit supplies a shaping parameter.

Outputs include PNG and vector PDF figures, a full-range error-versus-time comparison, `prediction_error_samples.csv` (issue/target timestamps, observed/predicted XYZ and errors), and `prediction_error_summary.json` (RMSE, mean error, P95, maximum, coverage, settings and source/input hashes). SVG is optional. Each vehicle uses its own lap-log time origin; all models and horizons share valid issue times within that vehicle. Initial history, the final longest-horizon interval and gapped windows are unscored. Only measured lap positions enter the causal fit; future observations are used for scoring. Overlapping forecasts are correlated, and these descriptive maps alone do not establish maneuver-specific superiority or calibrated warning thresholds.

The standard IMM is implemented in `scripts/imm_predictor.py` and currently integrated into **offline plot analysis**. Live dashboard/risk selectors retain CV/CA/CT; rule-based selection and recent-error weighting are deferred. The IMM runs a persistent CV/CA/CT EKF bank, uses Gaussian innovation likelihoods (including covariance normalisation), and mixes states and covariances before each observed update. It starts with equal model probabilities. All modes share augmented world-frame coordinates `[px,py,pz,vx,vy,vz,ax,ay,az,omega]`, allowing identity conversion during mixing: CV removes acceleration/turn rate; CA retains acceleration and removes turn rate; CT retains horizontal speed/turn rate, uses vertical CV and supplies centripetal acceleration for state interaction. The filter estimates turn rate from position observations after causal initialisation. The CT Jacobian includes the straight-line limit. This follows the [standard IMM filtering structure](https://www.mathworks.com/help/fusion/ref/trackingimm.html).

Each vehicle's filter consumes every available position observation once in timestamp order; forecast calls do not mutate it. An initial causal fit seeds the states, after which observations update persistent estimates. Telemetry gaps clear filter history, and backward seeks rebuild causally. Forecasts run predict-only IMM interaction and Markov transitions on substeps (default 0.05 s), without introducing future observations or likelihoods; the rollout step is configurable for convergence checks. Forecast position covariance combines within-model covariance with between-model mean disagreement. Covariance is exported on IMM rows but remains uncalibrated and does not yet resize the safety envelope.

Use `--imm-settings simulation/replay/imm_baseline.json` to explicitly supply the editable default research settings (partial JSON overrides are also accepted). Defaults are a 0.25 m position measurement standard deviation, white-acceleration intensity 0.5 m²/s³ for CV/CT, white-jerk intensity 2 m²/s⁵ for CA, CT turn-rate random-walk intensity 0.02 rad²/s³, and symmetric continuous-time mode exit rate 0.2/s (5 s nominal residence). For sample interval dt, transitions are `U + exp(-1.5*exit_rate*dt)*(I-U)`, where every element of U is 1/3; transition behaviour therefore accounts for irregular timestamps. Initial velocity/acceleration/turn-rate standard deviations are 2 m/s, 2 m/s² and 0.3 rad/s. These positive parameters are untuned assumptions, independent of flight-controller settings; they require separate tuning data and sensitivity evaluation. Tiny covariance regularisation is numerical, not a physical uncertainty model.

Additional outputs are `imm_model_probabilities.csv`, probability-versus-time figures and `filtered_prediction_errors.csv`. Separate single-model CV/CA/CT filters use identical observations, initialisation and noise assumptions, with no IMM interaction; their error statistics appear under `filtered_prediction_errors` in the JSON report. These controls distinguish changes due to filtering from changes due to model interaction. Main heat-map CV/CA/CT columns preserve the original quadratic-fit baselines. Model probabilities describe motion hypotheses and are not collision probabilities. Reported processing time includes offline IMM updates, independent filter controls and forecast covariance computation; it is not a live timing/deadline guarantee.

Selecting CT changes forecast paths and predicted envelope entries. Issue-time envelope axes still use the same observed velocity and configured margins; their size need not change merely because the predictor changes. Explicitly labelled CV CPA/TCPA remains the CV baseline. Offline reports include all three models and separately time the two-vehicle prediction stage. An ideal-circle test verifies CT mathematics, not superiority on race telemetry: held-out, maneuver-grouped error analysis and uncertainty calibration remain necessary before advisory thresholds are justified.

Run `/usr/bin/python3 scripts/replay_risk_baseline.py <vehicle-1-positions.csv> <vehicle-2-positions.csv> --pair-clearance-m <metres> --response-s <seconds> --output <research-output-folder>`. Outputs contain input/source hashes, settings, CV/CA/CT error statistics for each vehicle at 0.5, 1, 1.5 and 2 seconds, per-forecast risk metrics and risk-stage timing. Future observations are used only for error scoring. A causal quadratic fit over the preceding 0.5 s supplies the same position/velocity/acceleration estimate to all three models; this estimation method and window remain experimental. CV retains velocity; CA also retains acceleration. Interpolation never extrapolates or bridges gaps over 0.15 s. The analysis samples forecasts every 0.5 s; these windows overlap and are not independent trials.

Two explicit envelope baselines are compared: a fixed combined pair-separation sphere, and a dynamic sphere with radius `pair_clearance + max(0, closing_speed) * response_s + forecast_time * uncertainty_growth_mps`. The closing-speed term represents distance consumed during an assumed response allowance; the optional growth term represents an experimental error allowance. Neither is a verified pilot-response or confidence bound. The pair clearance includes both aircraft's protected sizes/margins once; it must be chosen independently of the race gap and later justified against vehicle dimensions and sensitivity experiments. It is required on the command line, as is the response allowance. Uncertainty growth defaults to zero pending calibration on separate data.

Each forecast reports the unchanged CV CPA/T_CPA baseline, minimum envelope clearance, first entry time and breach duration. A breach indicates a predicted crossing of the selected experimental boundary, not collision probability. CV, CA and CT paths are checked as continuous linear segments at 0.05 s spacing (an approximation for CA and CT). No advisory thresholds, probability calibration or control commands are introduced by replay. Calibrated uncertainty and warning-state persistence remain subsequent comparisons. Warning parameters require labelled encounter validation; an ordinary lap cannot establish missed-conflict or unnecessary-warning rates. Future observations, independently specified vehicle geometry and held-out encounters must supply that evaluation.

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

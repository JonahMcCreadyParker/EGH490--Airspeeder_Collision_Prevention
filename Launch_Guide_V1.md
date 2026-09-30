# Airspeeder launch guide

For Ubuntu 24.04 on WSL2 with ROS 2 Jazzy and Gazebo Harmonic. Run all commands in Ubuntu/WSL terminals.

## 1. Before starting — Terminal 1

Go to the workspace:

```bash
cd ~/development/airspeeder_ws
```

Optional: get the latest committed changes (if your local changes are ready):

```bash
git pull
```

Build if code or launch files changed, then source the workspace. Skip the build if nothing changed since the last successful build.

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## 2. Start everything — Terminal 1

```bash
ros2 launch airspeeder_core two_vehicle_sim.launch.py
```

Keep this terminal open. The launch starts:

- Gazebo with the two-vehicle world.
- The Gazebo-to-ROS bridge for `/test_vehicle_1/pose` and `/test_vehicle_2/pose`.
- Two `gazebo_state_adapter` nodes publishing `/vehicle_1/state` and `/vehicle_2/state`.
- Two `trajectory_predictor` nodes publishing `/vehicle_1/predicted_trajectory` and `/vehicle_2/predicted_trajectory`.

Expect the Gazebo window to open with both test vehicles and startup logs in Terminal 1. If the simulation is paused, press **Play** in Gazebo so state and trajectory messages can update.

## 3. Optional checks — Terminal 2

Open a second Ubuntu/WSL terminal and source the environment:

```bash
cd ~/development/airspeeder_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

List the vehicle topics:

```bash
ros2 topic list | grep -E 'test_vehicle|vehicle_[12]'
```

Expect both pose topics, both state topics, and both predicted trajectory topics listed above.

Inspect messages **one command at a time**. Press **Ctrl+C** to stop each echo before running the next:

```bash
ros2 topic echo /vehicle_1/state
ros2 topic echo /vehicle_2/state
ros2 topic echo /vehicle_1/predicted_trajectory
ros2 topic echo /vehicle_2/predicted_trajectory
```

Each echo should display incoming messages while the simulation is running. Stopping an echo leaves the simulation running.

Optional: check that Gazebo exposes the test vehicle topics:

```bash
gz topic -l | grep test_vehicle
```

## 4. Shut down

Press **Ctrl+C in Terminal 1** to stop the launch and its processes. Stop any active Terminal 2 echo with **Ctrl+C** too.

If Gazebo is stuck after shutdown, run:

```bash
pkill -f "gz sim"
```

This stops any matching `gz sim` processes, including other Gazebo simulations.

## Manual/debug fallback

For the original six-terminal setup, follow [AIRSPEEDER_TEST_TERMINALS.md](AIRSPEEDER_TEST_TERMINALS.md). Use it when you need to start Gazebo, the bridge, or individual nodes separately to investigate a problem.

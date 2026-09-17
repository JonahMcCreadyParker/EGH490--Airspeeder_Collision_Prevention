# Airspeeder Test Terminals

Start these terminals in order. Keep Terminals 1–6 running while testing; Terminal 7 is only for checks.

## Before starting

In every ROS 2 terminal (Terminals 2–7 and any ROS verification terminal), run:

```bash
cd ~/development/airspeeder_ws
source install/setup.bash
```

If the workspace code has changed, build it first:

```bash
cd ~/development/airspeeder_ws
colcon build
source install/setup.bash
```

## Terminal 1 — Gazebo simulation

**Purpose:** Start the two-vehicle Gazebo Harmonic world.

```bash
gz sim ~/development/airspeeder_ws/simulation/worlds/simple_vehicle.sdf --render-engine ogre
```

**Expected:** The Gazebo window opens and both vehicles appear and move.

## Terminal 2 — Gazebo-to-ROS bridge

**Purpose:** Bridge both Gazebo pose topics into ROS 2.

```bash
ros2 run ros_gz_bridge parameter_bridge \
'/test_vehicle_1/pose@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V' \
'/test_vehicle_2/pose@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V'
```

**Expected:** Two `Creating GZ->ROS Bridge` messages appear, one for each vehicle.

## Terminal 3 — Vehicle 1 state adapter

**Purpose:** Convert Vehicle 1 pose data into a vehicle state.

```bash
ros2 run airspeeder_core gazebo_state_adapter --ros-args \
-r __node:=vehicle_1_state_adapter \
-p input_pose_topic:=/test_vehicle_1/pose \
-p output_state_topic:=/vehicle_1/state \
-p vehicle_name:=vehicle_1
```

**Expected:** The terminal reports `vehicle_1 adapter started` and changing position/velocity values.

## Terminal 4 — Vehicle 2 state adapter

**Purpose:** Convert Vehicle 2 pose data into a vehicle state.

```bash
ros2 run airspeeder_core gazebo_state_adapter --ros-args \
-r __node:=vehicle_2_state_adapter \
-p input_pose_topic:=/test_vehicle_2/pose \
-p output_state_topic:=/vehicle_2/state \
-p vehicle_name:=vehicle_2
```

**Expected:** The terminal reports `vehicle_2 adapter started` and changing position/velocity values.

## Terminal 5 — Vehicle 1 trajectory predictor

**Purpose:** Predict Vehicle 1's future positions from its state.

```bash
ros2 run airspeeder_core trajectory_predictor --ros-args \
-r __node:=vehicle_1_trajectory_predictor \
-p input_state_topic:=/vehicle_1/state \
-p output_trajectory_topic:=/vehicle_1/predicted_trajectory \
-p vehicle_name:=vehicle_1
```

**Expected:** The terminal reports that Vehicle 1 prediction points are being published.

## Terminal 6 — Vehicle 2 trajectory predictor

**Purpose:** Predict Vehicle 2's future positions from its state.

```bash
ros2 run airspeeder_core trajectory_predictor --ros-args \
-r __node:=vehicle_2_trajectory_predictor \
-p input_state_topic:=/vehicle_2/state \
-p output_trajectory_topic:=/vehicle_2/predicted_trajectory \
-p vehicle_name:=vehicle_2
```

**Expected:** The terminal reports that Vehicle 2 prediction points are being published.

## Terminal 7 — Verification (optional)

List the relevant ROS 2 topics:

```bash
ros2 topic list | grep -E 'test_vehicle|vehicle_[12]'
```

Expected topics include:

```text
/test_vehicle_1/pose
/test_vehicle_2/pose
/vehicle_1/state
/vehicle_2/state
/vehicle_1/predicted_trajectory
/vehicle_2/predicted_trajectory
```

Inspect one topic at a time; press `Ctrl+C` when finished:

```bash
ros2 topic echo /vehicle_1/state
ros2 topic echo /vehicle_2/state
ros2 topic echo /vehicle_1/predicted_trajectory
ros2 topic echo /vehicle_2/predicted_trajectory
```

Check the Gazebo-side topics:

```bash
gz topic -l | grep test_vehicle
```

Expected:

```text
/test_vehicle_1/pose
/test_vehicle_2/pose
```

## Shutdown

Press `Ctrl+C` in each running terminal. Close the Gazebo window normally.

If Gazebo becomes stuck, run:

```bash
pkill -f "gz sim"
```

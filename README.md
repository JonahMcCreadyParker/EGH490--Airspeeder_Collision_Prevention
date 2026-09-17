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

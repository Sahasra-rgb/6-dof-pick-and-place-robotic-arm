# 6-DOF Pick-and-Place Robotic Arm

ROS 2 simulation of a six-degree-of-freedom robotic manipulator with forward and inverse kinematics, trajectory planning, and pick-and-place object handling.

> Simulation project. The Gazebo world and RViz visualization are provided; the supplied screenshots document the RViz pick-and-place sequence and Gazebo startup view.

## Package

The ROS 2 package is `arm_sim`.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3
- Gazebo Harmonic (for Gazebo simulation)

## Build

```bash
mkdir -p ~/arm_ws/src
# Place this repository's arm_sim package in ~/arm_ws/src/arm_sim
cd ~/arm_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
# Display the robot model in RViz
ros2 launch arm_sim display.launch.py

# RViz pick-and-place simulation
ros2 launch arm_sim rviz_sim.launch.py

# Gazebo world
ros2 launch arm_sim gazebo.launch.py rviz:=true
```

## Tests

```bash
ros2 run arm_sim self_test
```

## Project structure

```text
arm_sim/
├── arm_sim/       # Kinematics, planner, pick-place node, box state, tests
├── config/        # Controller configuration
├── launch/        # RViz and Gazebo launch files
├── resource/      # ament resource marker
├── rviz/          # RViz configuration
├── urdf/          # Robot description
└── worlds/        # Gazebo world
```

## Documentation

See [`docs/REPORT_TEMPLATE.md`](docs/REPORT_TEMPLATE.md) and [`docs/VIDEO_SCRIPT.md`](docs/VIDEO_SCRIPT.md).

## Notes

This repository contains simulation code and assets. It does not include a physical robot or claim hardware validation. Verify ROS 2 and Gazebo versions and installed dependencies on your system before running.

# 6-DOF Pick-and-Place Robotic Arm

ROS 2 simulation of a six-degree-of-freedom robotic manipulator with forward and inverse kinematics, trajectory planning, and pick-and-place object handling.

> Simulation project. Gazebo and RViz launch configurations are included. The supplied screenshots document the RViz pick-and-place sequence and a Gazebo startup view.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3 and NumPy
- Gazebo Harmonic (for Gazebo simulation)

## Get the project

Clone this repository as your ROS 2 workspace:

```bash
git clone https://github.com/Sahasra-rgb/6-dof-pick-and-place-robotic-arm.git ~/arm_ws
cd ~/arm_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
# Robot model with joint sliders in RViz
ros2 launch arm_sim display.launch.py

# RViz pick-and-place simulation
ros2 launch arm_sim rviz_sim.launch.py

# Gazebo world (optionally start RViz too)
ros2 launch arm_sim gazebo.launch.py rviz:=true
```

## Tests

```bash
ros2 run arm_sim self_test
```

## Package layout

```text
src/arm_sim/
├── arm_sim/       # Kinematics, planner, pick-place node, box tracker, tests
├── config/        # Controller configuration
├── launch/        # RViz and Gazebo launch files
├── resource/      # ament resource marker
├── rviz/          # RViz configuration
├── urdf/          # Robot description
└── worlds/        # Gazebo world
```

## Notes

This is a simulation project, not a physical hardware build. The screenshots and report should be added under `docs/` when included in the repository. Verify ROS 2 and Gazebo dependencies on your system before running.

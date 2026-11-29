# 6-DOF Arm: DH Modeling, IK and Pick-and-Place (ROS 2 Jazzy, RViz, Gazebo Harmonic)

```
arm_ws/
├── README.md
├── docs/REPORT_TEMPLATE.md
├── docs/VIDEO_SCRIPT.md
└── src/arm_sim/
    ├── arm_sim/kinematics.py
    ├── arm_sim/planner.py
    ├── arm_sim/pick_place_node.py
    ├── arm_sim/generate_urdf.py
    ├── arm_sim/self_test.py
    ├── urdf/arm.urdf.xacro
    ├── config/controllers.yaml
    ├── worlds/pick_place.sdf
    ├── rviz/arm.rviz
    └── launch/{display,rviz_sim,gazebo}.launch.py
```

## Prerequisites
```bash
sudo apt install -y ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-controller-manager python3-numpy python3-matplotlib
```

## Build
```bash
cd ~/arm_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Verify requirements
```bash
ros2 run arm_sim self_test
```
The project README records 12 requirement checks covering URDF/DH agreement, IK accuracy, trajectory smoothness, joint limits, box attachment/release, and gripper/floor clearances.

## Run
```bash
# Phase I: model and joint sliders
ros2 launch arm_sim display.launch.py

# Phases II + III: pick-and-place in RViz, no Gazebo required
ros2 launch arm_sim rviz_sim.launch.py

# Gazebo Harmonic + ros2_control
ros2 launch arm_sim gazebo.launch.py
# Add rviz:=true to open RViz too
```

The RViz-only node publishes the planned joint states. In Gazebo mode, the node sends a trajectory to the arm controller. The box is a visualization marker tracked from measured joint states and is shown in RViz; the Gazebo world contains the robot and colored pads, not a contact-physics cube.

## Use a different arm
Edit `DH`, `LIMITS`, and `HOME` in `src/arm_sim/arm_sim/kinematics.py`, regenerate the URDF with `python3 -m arm_sim.generate_urdf`, rebuild, and rerun the self-test. Update pick/place coordinates in `planner.py` and `worlds/pick_place.sdf` together.

See `docs/REPORT_TEMPLATE.md` and `docs/VIDEO_SCRIPT.md` for project documentation.

# Robotic Arm Simulation - Technical Report

1. Introduction and objectives
2. System architecture (diagram: URDF -> robot_state_publisher -> RViz/Gazebo; planner -> controller)
3. Kinematic model: DH table (insert from `kinematics.py`), frame assignment figure, transformation matrix
4. Forward kinematics: method, verification against URDF (self_test result)
5. Inverse kinematics: damped least squares, formula `dq = J^T (J J^T + lambda^2 I)^-1 e`, joint limits, warm start
6. Accuracy results: paste `~/arm_results/metrics.txt` (end-effector error < 1 mm)
7. Task planning: phases, cubic joint trajectories, `trajectory.png`, why velocities are smooth
8. Simulation setup: RViz and Gazebo screenshots, controller configuration
9. Limitations and future work (gripper, collision-free planning, analytical IK)
10. Code structure and how to run (copy README sections 1-5)

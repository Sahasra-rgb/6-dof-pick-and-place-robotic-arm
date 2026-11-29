"""Phases II+III in RViz only: IK-planned pick-and-place, no Gazebo needed."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("arm_sim")
    xacro_file = os.path.join(share, "urdf", "arm.urdf.xacro")
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(share, "rviz", "arm.rviz")]),
        Node(package="arm_sim", executable="pick_place",
             parameters=[{"mode": "joint_states", "loop": True}], output="screen"),
    ])

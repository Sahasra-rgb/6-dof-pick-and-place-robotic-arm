"""Gazebo Harmonic (ROS 2 Jazzy) + ros2_control + pick-and-place. Optional RViz: rviz:=true"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("arm_sim")
    xacro_file = os.path.join(share, "urdf", "arm.urdf.xacro")
    world = os.path.join(share, "worlds", "pick_place.sdf")
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": f"-r {world}"}.items())
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[{"robot_description": robot_description, "use_sim_time": True}])
    spawn = Node(package="ros_gz_sim", executable="create",
                 arguments=["-topic", "robot_description", "-name", "arm", "-z", "0.0"], output="screen")
    clock = Node(package="ros_gz_bridge", executable="parameter_bridge",
                 arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"], output="screen")
    jsb = Node(package="controller_manager", executable="spawner",
               arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"])
    arm = Node(package="controller_manager", executable="spawner",
               arguments=["arm_controller", "--controller-manager", "/controller_manager"])
    task = Node(package="arm_sim", executable="pick_place",
                parameters=[{"mode": "controller", "loop": True}], output="screen")
    rviz = Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
                arguments=["-d", os.path.join(share, "rviz", "arm.rviz")],
                parameters=[{"use_sim_time": True}])
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false"), gz, rsp, clock, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm])),
        RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[task])), rviz,
    ])

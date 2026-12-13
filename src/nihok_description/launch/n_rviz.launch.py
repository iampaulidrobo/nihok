"""Nihok in RViz only, with sliders to move every joint.

    ros2 launch nihok_description n_rviz.launch.py               # xacro: colours and sensors
    ros2 launch nihok_description n_rviz.launch.py model:=urdf   # plain URDF from the Blender export, no colours
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

PKG = "nihok_description"
MODELS = {
    "xacro": "n_s_my_robot.urdf.xacro",  # colours, plus the lidar and IMU for Gazebo
    "urdf": "my_robot_6ft.urdf",         # plain URDF (the suit fitted to a 6 ft wearer): placeholder material only
}


def robot_description(model):
    if model not in MODELS:
        raise ValueError(f"model:={model} is not one of {', '.join(MODELS)}")
    path = os.path.join(get_package_share_directory(PKG), "urdf", MODELS[model])
    return xacro.process_file(path).toxml() if model == "xacro" else open(path).read()


def nodes(context):
    description = robot_description(LaunchConfiguration("model").perform(context))
    rviz_config = os.path.join(get_package_share_directory(PKG), "rviz", "n_display.rviz")
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": description}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui", output="screen"),
        Node(package="rviz2", executable="rviz2", output="screen", arguments=["-d", rviz_config]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="xacro", choices=list(MODELS),
                              description="xacro (colours and sensors) or urdf (plain Blender export)"),
        OpaqueFunction(function=nodes),
    ])

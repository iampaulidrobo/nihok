"""Nihok in Gazebo and RViz together: Gazebo drives the robot, RViz shows it with the lidar scan.

    ros2 launch nihok_description n_combined.launch.py               # xacro: colours, lidar, IMU, joint states
    ros2 launch nihok_description n_combined.launch.py model:=urdf   # plain URDF: no colours, no sensors
    ros2 launch nihok_description n_combined.launch.py lidar:=3d     # the 16-channel LiDAR: /points in RViz
Takes the same arguments as n_gazebo.launch.py (model, lidar, world, z, x, y, yaw).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = "nihok_description"


def generate_launch_description():
    share = get_package_share_directory(PKG)
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="xacro", choices=["xacro", "urdf"],
                              description="xacro (colours and sensors) or urdf (plain Blender export)"),
        DeclareLaunchArgument("lidar", default_value="2d", choices=["2d", "3d", "both"],
                              description="2d: one plane -> /scan; 3d: 16 channels -> /points; both: the two"),
        DeclareLaunchArgument("world", default_value="n_small_world.sdf", description="world file in world/ (my_world.sdf: the empty plane)"),
        DeclareLaunchArgument("x", default_value="", description="spawn x (default: the world's spawn point)"),
        DeclareLaunchArgument("y", default_value="", description="spawn y (default: the world's spawn point)"),
        DeclareLaunchArgument("yaw", default_value="0.0", description="spawn heading in radians"),
        DeclareLaunchArgument("z", default_value="0.05", description="spawn height of base_footprint (the floor under the feet) in metres: 0.05 drops it 5 cm"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "n_gazebo.launch.py")),
            launch_arguments={k: LaunchConfiguration(k) for k in ("model", "lidar", "world", "z", "x", "y", "yaw")}.items()),
        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", os.path.join(share, "rviz", "n_combined.rviz")],
             parameters=[{"use_sim_time": True}]),
    ])

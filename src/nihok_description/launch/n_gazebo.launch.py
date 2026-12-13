"""Nihok in Gazebo Harmonic only: the world, the robot, and the ROS <-> Gazebo bridge.

    ros2 launch nihok_description n_gazebo.launch.py               # xacro: colours, lidar, IMU, joint states
    ros2 launch nihok_description n_gazebo.launch.py model:=urdf   # plain URDF: no colours, no sensors
    ros2 launch nihok_description n_gazebo.launch.py z:=0.5        # spawn higher up
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

PKG = "nihok_description"
MODELS = {
    "xacro": "n_s_my_robot.urdf.xacro",  # colours, plus the lidar, IMU and joint-state plugins
    "urdf": "my_robot_6ft.urdf",         # plain URDF (the suit fitted to a 6 ft wearer): no colours, no Gazebo plugins
}


def robot_description(model):
    if model not in MODELS:
        raise ValueError(f"model:={model} is not one of {', '.join(MODELS)}")
    path = os.path.join(get_package_share_directory(PKG), "urdf", MODELS[model])
    return xacro.process_file(path).toxml() if model == "xacro" else open(path).read()


def nodes(context):
    share = get_package_share_directory(PKG)
    description = robot_description(LaunchConfiguration("model").perform(context))
    world = os.path.join(share, "world", LaunchConfiguration("world").perform(context))
    gz_sim = os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_sim),
                                 launch_arguments={"gz_args": f"-r -v4 {world}"}.items()),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": description, "use_sim_time": True}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-name", "nihok", "-topic", "robot_description",
                        "-z", LaunchConfiguration("z").perform(context)]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(share, "param", "n_gaz_bridge.yaml")}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="xacro", choices=list(MODELS),
                              description="xacro (colours and sensors) or urdf (plain Blender export)"),
        DeclareLaunchArgument("world", default_value="my_world.sdf", description="world file in world/"),
        DeclareLaunchArgument("z", default_value="0.05", description="spawn height of base_footprint (the floor under the feet) in metres: 0.05 drops it 5 cm"),
        OpaqueFunction(function=nodes),
    ])

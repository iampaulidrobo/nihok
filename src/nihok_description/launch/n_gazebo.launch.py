"""Nihok in Gazebo Harmonic only: the world, the robot, and the ROS <-> Gazebo bridge.

    ros2 launch nihok_description n_gazebo.launch.py               # xacro: colours, lidar, IMU, joint states
    ros2 launch nihok_description n_gazebo.launch.py model:=urdf   # plain URDF: no colours, no sensors
    ros2 launch nihok_description n_gazebo.launch.py z:=0.5        # spawn higher up
    ros2 launch nihok_description n_gazebo.launch.py world:=my_world.sdf   # the empty plane
    ros2 launch nihok_description n_gazebo.launch.py x:=5 y:=2     # somewhere else (default: the world's spawn point)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

PKG = "nihok_description"
MODELS = {
    "xacro": "n_s_my_robot.urdf.xacro",  # colours, plus the lidar, IMU and joint-state plugins
    "urdf": "my_robot_6ft.urdf",         # plain URDF (the suit fitted to a 6 ft wearer): no colours, no Gazebo plugins
}
SPAWN = {"n_small_world.sdf": (1.5, 0.75, 1.5708)}  # x, y in metres, yaw in radians: in the corridor, facing the
                                                    # Lab door (arms along the corridor); other worlds: the origin


def robot_description(model):
    if model not in MODELS:
        raise ValueError(f"model:={model} is not one of {', '.join(MODELS)}")
    path = os.path.join(get_package_share_directory(PKG), "urdf", MODELS[model])
    return xacro.process_file(path).toxml() if model == "xacro" else open(path).read()


def nodes(context):
    share = get_package_share_directory(PKG)
    description = robot_description(LaunchConfiguration("model").perform(context))
    name = LaunchConfiguration("world").perform(context)
    world = os.path.join(share, "world", name)
    nx, ny, nyaw = SPAWN.get(name, (0.0, 0.0, 0.0))
    x = LaunchConfiguration("x").perform(context) or str(nx)
    y = LaunchConfiguration("y").perform(context) or str(ny)
    yaw = LaunchConfiguration("yaw").perform(context) or str(nyaw)
    gz_sim = os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_sim),
                                 launch_arguments={"gz_args": f"-r -v4 {world}"}.items()),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": description, "use_sim_time": True}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-name", "nihok", "-topic", "robot_description", "-x", x, "-y", y,
                        "-z", LaunchConfiguration("z").perform(context),
                        "-Y", yaw]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(share, "param", "n_gaz_bridge.yaml")}]),
    ]


def generate_launch_description():
    share = get_package_share_directory(PKG)
    return LaunchDescription([
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(share, "models")),  # the wall pieces
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(share, "props")),   # the obstacles
        DeclareLaunchArgument("model", default_value="xacro", choices=list(MODELS),
                              description="xacro (colours and sensors) or urdf (plain Blender export)"),
        DeclareLaunchArgument("world", default_value="n_small_world.sdf", description="world file in world/ (my_world.sdf: the empty plane)"),
        DeclareLaunchArgument("x", default_value="", description="spawn x in metres (default: the world's spawn point, else 0)"),
        DeclareLaunchArgument("y", default_value="", description="spawn y in metres (default: the world's spawn point, else 0)"),
        DeclareLaunchArgument("yaw", default_value="", description="spawn heading in radians (default: the world's spawn heading, else 0)"),
        DeclareLaunchArgument("z", default_value="0.05", description="spawn height of base_footprint (the floor under the feet) in metres: 0.05 drops it 5 cm"),
        OpaqueFunction(function=nodes),
    ])

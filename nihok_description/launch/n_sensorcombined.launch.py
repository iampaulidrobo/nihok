from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    
    # --------------------
    # Paths
    # --------------------
    pkg_path = get_package_share_directory("testvis")
    world_file = os.path.join(pkg_path, "world", "my_world.sdf")

    urdf_file = os.path.join(
        pkg_path,
        "urdf",
        "n_s_my_robot.urdf"
    )

    ros_gz_sim_pkg_path = get_package_share_directory("ros_gz_sim")
    gz_launch_path = os.path.join(
        ros_gz_sim_pkg_path,
        "launch",
        "gz_sim.launch.py"
    )

    # --------------------
    # Robot description (URDF)
    # --------------------
    robot_description = {
        "robot_description": ParameterValue(
            Command([
                "xacro ",
                PathJoinSubstitution([
                    get_package_share_directory("testvis"),
                    "urdf",
                    "n_s_my_robot.urdf.xacro",
                ]),
            ]),
            value_type=str,
        )
}

    # robot_description = {
    #     "robot_description": ParameterValue(
    #         Command(["cat ", urdf_file]),
    #         value_type=str
    #     )
    # }

    # --------------------
    # Robot State Publisher
    # --------------------
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": True}],
    )

    # --------------------
    # Gazebo Harmonic (gz sim)
    # --------------------
    gz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch_path),
        launch_arguments={
            "gz_args": f"-r -v4 {world_file}",
            
        }.items(),
    )

    # --------------------
    # Spawn robot
    # --------------------
    gz_spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "my_robot",
            "-topic", "robot_description",
        ],
        output="screen",
    )
    bridge_params = os.path.join(
    get_package_share_directory('testvis'),
    'param',
    'n_gaz_bridge.yaml'
)

    start_gazebo_ros_bridge_cmd = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '--ros-args',
            '-p',
            f'config_file:={bridge_params}',
        ],
        output='screen',
    )

    return LaunchDescription([
        gz_launch,
        robot_state_publisher_node,
        gz_spawn,
        start_gazebo_ros_bridge_cmd
    ])

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    pkg_share = FindPackageShare('my_robot_description')

    urdf_file = PathJoinSubstitution([pkg_share, 'urdf', 'my_robot.urdf'])

    # Read URDF content at launch-generation time
    import os
    urdf_path = os.path.join(
        os.getenv('COLCON_CURRENT_PREFIX', ''),  # fallback if needed
    )

    # Better: read relative to this file
    import pathlib
    this_dir = pathlib.Path(__file__).resolve().parent.parent
    urdf_path = this_dir / 'urdf' / 'my_robot.urdf'
    robot_description = urdf_path.read_text()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen'
    )
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        output='screen'
    )
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        output='screen'
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen'
    )

    return LaunchDescription([robot_state_publisher_node, rviz_node,joint_state_publisher_node,joint_state_publisher_gui_node])

import os

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('leg_bringup')

    # robot_state_publisher node
    urdf = PathJoinSubstitution([
        FindPackageShare('leg_model'), 'urdf', 'leg.urdf.xacro'
    ])
    robot_description = Command(['xacro ', urdf])
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description}
        ],
    )

    # RViz2 node
    rviz_config = PathJoinSubstitution([pkg_share, 'config', 'leg.rviz'])
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
    )

    # Path ke file YAML
    controller_config = os.path.join(
        get_package_share_directory('leg_bringup'),
        'config',
        'leg_control.yaml',
    )

    # Jalankan controller_manager
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{'robot_description': robot_description}, controller_config],
        output='screen',
    )

    # Spawn joint_state_broadcaster (pengganti joint_state_publisher_gui)
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
    )

    # Spawn joint_trajectory_controller
    joint_trajectory_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_trajectory_controller'],
    )
    node_list = [
        robot_state_publisher_node,
        rviz2_node,
        control_node,
        joint_state_broadcaster_spawner,
        joint_trajectory_controller_spawner,
    ]

    return LaunchDescription(node_list)
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Ganti 'nama_paket_kamu' dengan nama paket ROS 2 kamu
    pkg_name = 'arm_model'
    file_subpath = 'urdf/suku.urdf'
    pkg_share = get_package_share_directory(pkg_name)
    
    # Mencari lokasi lengkap file suku.urdf
    urdf_path = os.path.join(get_package_share_directory(pkg_name), file_subpath)
    rviz_config_path = os.path.join(pkg_share, 'rviz', 'display.rviz')
    
    # Membaca isi file suku.urdf secara langsung
    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read()
    
    # 1. Node Robot State Publisher
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc}]
    )

    rviz_config_path = os.path.join(
        get_package_share_directory('arm_model'),
        'rviz',
        'disoplay.rviz'
    )
    
    # 2. Node Joint State Publisher GUI (untuk slider sendi)
    node_joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui'
    )
    
    # 3. Node RViz2
    node_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
    )

    return LaunchDescription([
        node_robot_state_publisher,
        node_joint_state_publisher_gui,
        node_rviz
    ])
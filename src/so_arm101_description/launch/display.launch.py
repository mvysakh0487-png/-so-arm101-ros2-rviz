import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_name = 'so_arm101_description'
    package_share_dir = get_package_share_directory(package_name)
    xacro_path = os.path.join(package_share_dir, 'urdf', 'so101_arm.urdf.xacro')

    mesh_dir = 'package://so_arm101_description/meshes'

    robot_description = xacro.process_file(
        xacro_path,
        mappings={
            'variant': 'follower',
            'mesh_dir': mesh_dir,
            'add_transmissions': 'false',
            'use_ros2_control': 'false',
        },
    ).toxml()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'publish_frequency': 30.0,
            }]
        ),
        Node(
            package='arm_controller',
            executable='move_arm',
            name='move_arm',
            output='screen',
            parameters=[{
                'mode': 'wave',
                'publish_rate': 10.0,
                'amplitude': 0.6,
                'speed': 1.0,
            }],
        ),
    ])

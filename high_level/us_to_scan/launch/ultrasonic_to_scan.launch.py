import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('ultrasonic_to_scan'), 'config', 'params.yaml')
    return LaunchDescription([
        Node(
            package='ultrasonic_to_scan',
            executable='ultrasonic_to_scan',
            name='ultrasonic_to_scan',
            output='screen',
            parameters=[params],
        ),
    ])

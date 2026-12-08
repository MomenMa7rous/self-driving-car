import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('maze_solver'),
                          'config', 'maze_solver.yaml')
    return LaunchDescription([
        Node(
            package='maze_solver',
            executable='maze_solver_node',
            name='maze_solver',
            output='screen',
            parameters=[params],
        )
    ])

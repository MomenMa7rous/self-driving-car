import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


MAZE_START_DELAY_S = 5.0  

def generate_launch_description():
    use_sim_time_arg = LaunchConfiguration('use_sim_time')
    use_sim_time = ParameterValue(use_sim_time_arg, value_type=bool)

    mapping_launch = os.path.join(
        get_package_share_directory('mapping'),
        'launch',
        'map_launch.launch.py',
    )

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(mapping_launch),
        launch_arguments={'use_sim_time': use_sim_time_arg}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock (true for Gazebo, false for the real robot)',
        ),
        Node(
            package='robot_runner',
            executable='odometry_node',
            name='odometry',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='robot_runner',
            executable='ultrasonic_to_scan',
            name='ultrasonic_to_scan_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        mapping,  # slam_toolbox + rviz2, same use_sim_time
        # Start the maze solver after odometry / ultrasonic / SLAM are up.
        TimerAction(
            period=MAZE_START_DELAY_S,
            actions=[
                Node(
                    package='maze_solver',
                    executable='maze_solver',
                    name='maze_solver',
                    output='screen',
                    parameters=[{'use_sim_time': use_sim_time}],
                ),
            ],
        ),
    ])
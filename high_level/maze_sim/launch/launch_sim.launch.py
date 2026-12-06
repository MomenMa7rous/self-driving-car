import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('maze_sim')
    world = os.path.join(pkg, 'worlds', 'maze_world.sdf')
    xacro_file = os.path.join(pkg, 'urdf', 'maze_bot.urdf.xacro')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')

    resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world}'}.items())

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'maze_bot',
                   '-x', '0.0', '-y', '1.95', '-z', '0.05', '-Y', '-1.5708'],
        output='screen')

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen')

    splitter = Node(
        package='maze_sim', executable='wheel_setpoint_splitter',
        parameters=[{'use_sim_time': True}], output='screen')

    return LaunchDescription([resource_path, gazebo, rsp, spawn, bridge, splitter])

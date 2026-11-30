import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_name = 'obstacle_detector'
    pkg_share = get_package_share_directory(pkg_name)

    default_params_file = os.path.join(pkg_share, 'config', 'params.yaml')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Path to the ROS 2 parameters file (contains obstacle_extractor and obstacle_tracker sections)'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use /clock from Gazebo'
    )

    sim_time = {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}

    obstacle_extractor_node = Node(
        package=pkg_name,
        executable='obstacle_extractor_node',
        name='obstacle_extractor',
        output='screen',
        parameters=[params_file, sim_time],
    )


    obstacle_tracker_node = Node(
        package=pkg_name,
        executable='obstacle_tracker_node',
        name='obstacle_tracker',
        output='screen',
        parameters=[params_file, sim_time],
    )

    return LaunchDescription([
        params_file_arg,
        use_sim_time_arg,
        obstacle_extractor_node,
        obstacle_tracker_node,
    ])

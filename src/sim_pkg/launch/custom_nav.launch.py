import os
from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.conditions import IfCondition
 
 
def launch_setup(context, *args, **kwargs):
    package_name = 'sim_pkg'
    use_sim_time = LaunchConfiguration('use_sim_time')
    world_mode = LaunchConfiguration('world').perform(context)
    teleop_mode = LaunchConfiguration('teleop').perform(context)
    path_to_urdf = get_package_share_path('sim_pkg') / 'urdfs' / 'robot.urdf.xacro'
    world = get_package_share_path('sim_pkg') / 'worlds' / f'{world_mode}.sdf'
    gz_ros_bridge = get_package_share_path('sim_pkg') / 'config' / 'gz_ros_bridge.yaml'
    ekf_config_path = get_package_share_path('sim_pkg') / 'config' / 'ekf.yaml'
    joystick_config_file = get_package_share_path('sim_pkg') / 'config' / 'joystick.yaml'
 
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(
                Command(['xacro ', str(path_to_urdf)]), value_type=str
            ),
            'use_sim_time': use_sim_time
        }]
    )
 
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [str(get_package_share_path('ros_gz_sim') / 'launch' / 'gz_sim.launch.py')]
        ),
        launch_arguments={"gz_args": [" -r -v 4 ", str(world)]}.items(),
    )
 
    robot_spawner = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "/robot_description",
            "-x", "0", "-y", "0", "-z", "1.0",
        ],
        output="screen",
        parameters=[{'use_sim_time': use_sim_time}]
    )
 
    gz_ros_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '--ros-args',
            '-p',
            f'config_file:={str(gz_ros_bridge)}',
        ],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
 
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            str(ekf_config_path),
            {'use_sim_time': use_sim_time}
        ],
        condition=IfCondition(LaunchConfiguration('ekf'))
    )
 
    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        parameters=[
            os.path.join(get_package_share_directory(package_name), 'config', 'twist_mux.yaml'),
            {'use_sim_time': use_sim_time}
        ],
        remappings=[('/cmd_vel_out', '/diff_drive_controller/cmd_vel')]
    )
 
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')]),
        launch_arguments={
            'slam_params_file': os.path.join(get_package_share_directory(package_name), 'config', 'custom_slam_params.yaml'),
            'use_sim_time': use_sim_time,
        }.items()
    )
 
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'custom_navigation_launch.py')]),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': os.path.join(get_package_share_directory(package_name), 'config', 'custom_nav_params.yaml'),
        }.items()
    )
 
    obstacle_detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('obstacle_detector'), 'launch', 'obstacle_detector.launch.py')]),
        launch_arguments={
           'use_sim_time': use_sim_time,
           'params_file': os.path.join(get_package_share_directory(package_name), 'config', 'params.yaml'),
        }.items(),
    )
 
    obstacle_filter = Node(
        package='custom_nav',
        executable='obstacle_filter',
        name='obstacle_filter',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
 
    common_actions = [
        robot_state_publisher_node,
        gz_sim,
        robot_spawner,
        gz_ros_bridge_node,
        ekf_node,
        twist_mux,
        slam_toolbox,
        nav2,
        obstacle_detector,
        obstacle_filter,
    ]
 
    sphere_scenarios = {
        # crosses the corridor at x = 5 between y = -1.5 and y = 1.5
        'corridor_crossing': {'mode': 'line', 'direction': [0.0, 1.0],
                              'min_offset': -1.5, 'max_offset': 1.5},
        # drives from x = 12 down the centre line to x = -1, then back
        'corridor_headon': {'mode': 'line', 'direction': [-1.0, 0.0],
                            'min_offset': 0.0, 'max_offset': 13.0},
        # 6 m wide corridor: circles (9, 0) counterclockwise with a 2 m radius, starting at (11, 0)
        'corridor_circle': {'mode': 'circle', 'center_offset': [-1.5, 0.0], 'clockwise': False},
    }
    if world_mode in sphere_scenarios:
        common_actions.append(Node(
            package='custom_nav',
            executable='sphere_mover.py',
            name='sphere_mover',
            output='screen',
            parameters=[{
                **sphere_scenarios[world_mode],
                'model_name': 'test_sphere',
                'speed': 1.0,
                'start_delay': 10.0,
                'use_sim_time': use_sim_time,
            }]
        ))
 
 
    if teleop_mode == 'keyboard':
        teleop_node = Node(
            package='teleop_twist_keyboard',
            executable='teleop_twist_keyboard',
            name='teleop_keyboard_node',
            remappings=[('/cmd_vel', '/cmd_vel_teleop')],
            parameters=[{'stamped': True}],
            prefix='gnome-terminal --'  # opens a new terminal window for keyboard control
        )
        return common_actions + [teleop_node]
 
    elif teleop_mode == 'joystick':
        joy_node = Node(
            package='joy',
            executable='joy_node',
            parameters=[joystick_config_file],
        )
        teleop_node = Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_node',
            parameters=[joystick_config_file],
            remappings=[('/cmd_vel', '/diff_drive_controller/cmd_vel')]
        )
        return common_actions + [joy_node, teleop_node]
 
    else:
        raise ValueError(
            f"Invalid mode '{teleop_mode}'. "
            f"Use 'keyboard' or 'joystick'."
        )
 
 
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true'),
        DeclareLaunchArgument(
            'world',
            default_value='corridor_headon',
            description='modes: simple, warehouse, test, corridor_crossing, corridor_headon, corridor_circle'),
        DeclareLaunchArgument(
            'teleop',
            default_value='keyboard',
            description='modes: keyboard, joystick'),
        DeclareLaunchArgument(
            'ekf',
            default_value='true',
            description='If EKF node should be started.'),
        OpaqueFunction(function=launch_setup)
    ])
 
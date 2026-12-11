import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    use_sim_time = LaunchConfiguration('use_sim_time')
    debug = LaunchConfiguration('debug')

    declare_serial_port = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial port for micro_ros_agent to communicate with the ESP32',
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock',
    )
    declare_debug = DeclareLaunchArgument(
        'debug',
        default_value='false',
        description='Set log level to debug for all stack nodes',
    )

    log_level = PythonExpression(["'debug' if '", debug, "' == 'true' else 'info'"])

    rplidar_ros_dir = get_package_share_directory('rplidar_ros')
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')

    micro_ros_agent = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        arguments=['serial', '--dev', serial_port, '--baudrate', '115200'],
        output='screen',
    )

    wheel_odometry = Node(
        package='control_system',
        executable='wheel_odometry',
        arguments=['--ros-args', '--log-level', log_level],
        output='screen',
    )

    trajectory_generation = Node(
        package='control_system',
        executable='trajectory_generation',
        arguments=['--ros-args', '--log-level', log_level],
        output='screen',
    )

    walker_controller = Node(
        package='control_system',
        executable='walker_controller',
        arguments=['--ros-args', '--log-level', log_level],
        output='screen',
    )

    ui_node = Node(
        package='path_planning',
        executable='ui_node',
        arguments=['--ros-args', '--log-level', log_level],
        output='screen',
    )

    path_generation_node = Node(
        package='path_planning',
        executable='path_generation_node',
        arguments=['--ros-args', '--log-level', log_level],
        output='screen',
    )

    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    rplidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rplidar_ros_dir, 'launch', 'view_rplidar_a1_filtered.launch.py')
        )
    )

    return LaunchDescription([
        declare_serial_port,
        declare_use_sim_time,
        declare_debug,
        micro_ros_agent,
        wheel_odometry,
        trajectory_generation,
        walker_controller,
        ui_node,
        path_generation_node,
        slam_toolbox,
        rplidar,
    ])

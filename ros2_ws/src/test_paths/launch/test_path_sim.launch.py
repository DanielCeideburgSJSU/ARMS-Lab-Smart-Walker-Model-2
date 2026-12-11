"""Simulated test-path run: sim + control stack + path_runner.

Deliberately does NOT start path_generation_node — it also publishes /path
and would fight the injected test paths.

    ros2 launch test_paths test_path_sim.launch.py shape:=circle radius:=1.0
    ros2 launch test_paths test_path_sim.launch.py shape:=out_and_back length:=3.0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def farg(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    return LaunchDescription([
        DeclareLaunchArgument('shape', default_value='straight',
                              description='straight|out_and_back|circle|square|zigzag'),
        DeclareLaunchArgument('length', default_value='3.0'),
        DeclareLaunchArgument('radius', default_value='1.0'),
        DeclareLaunchArgument('side', default_value='2.0'),
        DeclareLaunchArgument('direction', default_value='left'),

        Node(package='test_simulator', executable='robot_simulator'),
        Node(package='control_system', executable='wheel_odometry'),
        Node(package='control_system', executable='trajectory_generation'),
        Node(package='control_system', executable='walker_controller'),
        Node(
            package='test_paths',
            executable='path_runner',
            output='screen',
            parameters=[{
                'shape': LaunchConfiguration('shape'),
                'length': farg('length'),
                'radius': farg('radius'),
                'side': farg('side'),
                'direction': LaunchConfiguration('direction'),
            }],
        ),
    ])

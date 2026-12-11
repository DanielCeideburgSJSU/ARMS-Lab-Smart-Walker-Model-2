from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='path_planning',
            executable='ui_node',
        ),
        Node(
            package='path_planning',
            executable='path_generation_node',
        ),
        
        Node(
            package='test_simulator',
            executable='robot_simulator',
        ),
        Node(
            package='test_simulator',
            executable='obstacle_map_simulator',
        )
    ])
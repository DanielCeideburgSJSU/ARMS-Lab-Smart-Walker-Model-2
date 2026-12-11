import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    rplidar_ros_dir = get_package_share_directory('rplidar_ros')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(rplidar_ros_dir, 'launch', 'rplidar_a1_launch.py')
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(rplidar_ros_dir, 'launch', 'angle_range_laser_filter.launch.py')
            )
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(rplidar_ros_dir, 'rviz', 'rplidar_ros_filtered.rviz')],
            output='screen',
        )
    ])

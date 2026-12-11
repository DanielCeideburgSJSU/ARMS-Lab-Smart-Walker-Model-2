import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
W = os.path.expanduser("~/ros2_walker/src/walker_interfaces")
def generate_launch_description():
    rp = get_package_share_directory("rplidar_ros")
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(rp, "launch", "rplidar_a1_launch.py")),
                                 launch_arguments={"serial_port": "/dev/walker_lidar"}.items()),
        Node(package="laser_filters", executable="scan_to_scan_filter_chain", name="laser_filter",
             parameters=[os.path.join(W, "config", "angle_range_laser_config.yaml")]),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
             arguments=["-d", os.path.join(W, "rviz", "rplidar_ros_filtered.rviz")]),
    ])

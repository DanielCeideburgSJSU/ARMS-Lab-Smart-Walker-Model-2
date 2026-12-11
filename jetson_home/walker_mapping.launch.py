# Smart walker - room mapping (LiDAR + wheel odometry + slam_toolbox)
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
W = os.path.expanduser("~/ros2_walker/src/walker_interfaces")
def generate_launch_description():
    rp = get_package_share_directory("rplidar_ros")
    st = get_package_share_directory("slam_toolbox")
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(rp, "launch", "rplidar_a1_launch.py")),
                                 launch_arguments={"serial_port": "/dev/walker_lidar"}.items()),
        Node(package="laser_filters", executable="scan_to_scan_filter_chain", name="laser_filter",
             parameters=[os.path.join(W, "config", "angle_range_laser_config.yaml")]),
        Node(package="control_system", executable="wheel_odometry", output="screen",
             parameters=[{"position_mode": True, "laser_offset_x": 1.12, "wheel_diameter": 0.235,
                          "wheel_base": 0.66, "publish_map_odom": False}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(st, "launch", "online_async_launch.py")),
                                 launch_arguments={"slam_params_file": os.path.expanduser("~/walker_slam.yaml"),
                                                   "use_sim_time": "false"}.items()),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="screen"),
    ])

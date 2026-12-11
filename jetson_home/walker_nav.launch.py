"""walker_nav.launch.py - Felix's goal-only path planning on the new walker.

Run (after ~/start_agents.sh, and WITHOUT walker_start.sh / guard_on.sh):
    ros2 launch ~/walker_nav.launch.py

What starts:
  1. ~/walker_mapping.launch.py  (LiDAR + laser filter + wheel odometry +
     slam_toolbox + RViz). SLAM runs live like in Felix's full_stack, so the
     map starts at wherever the walker is standing - no pose estimate needed.
  2. Felix's planner:   path_planning/path_generation_node (C++ D* Lite)
  3. Felix's UI:        path_planning/ui_node (click twice: goal, then heading;
                        "Motors: ON/OFF" button = motor stop)
  4. Felix's trajectory: control_system/trajectory_generation
  5. Felix's controller: control_system/walker_controller (Kanayama)
       - its wheel outputs are REMAPPED to /nav_*_wheel_velocity
  6. ~/nav_bridge.py     -> /input_twist   (caps + gentle accel)
  7. ~/obstacle_guard.py -> /input_twist_safe
  8. cmd_vel_to_wheels   /input_twist_safe -> left/right_wheel_velocity

Speed caps for first tests are the launch args below.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HOME = os.path.expanduser('~')


def generate_launch_description():
    max_speed = LaunchConfiguration('max_speed')
    max_turn = LaunchConfiguration('max_turn')
    start_mapping = LaunchConfiguration('start_mapping')
    start_guard = LaunchConfiguration('start_guard')

    args = [
        DeclareLaunchArgument('max_speed', default_value='0.15',
                              description='Forward speed cap, m/s (handle mode uses 0.15)'),
        DeclareLaunchArgument('max_turn', default_value='0.30',
                              description='Turn-rate cap, rad/s'),
        DeclareLaunchArgument('start_mapping', default_value='true',
                              description='Include ~/walker_mapping.launch.py'),
        DeclareLaunchArgument('start_guard', default_value='true',
                              description='Start ~/obstacle_guard.py'),
    ]

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(HOME, 'walker_mapping.launch.py')),
        condition=IfCondition(start_mapping),
    )

    planner = Node(
        package='path_planning', executable='path_generation_node',
        name='path_generation_node', output='screen',
        parameters=[{
            # Felix's footprint is for the old walker. Only used to check that a
            # goal pose fits. New walker: LiDAR is 1.12 m ahead of the axle.
            'robot_width': 0.71,       # MEASURE outer frame width
            'robot_length': 1.14,      # MEASURE axle -> front of frame
            'inflation_radius_m': 0.45,
            'goal_reached_radius_m': 0.20,
        }],
    )

    ui = Node(
        package='path_planning', executable='ui_node',
        name='ui_node', output='screen',
        parameters=[{'robot_width': 0.71, 'robot_length': 1.14}],
    )

    trajectory = Node(
        package='control_system', executable='trajectory_generation',
        name='trajectory_generation', output='screen',
        parameters=[{'v_max': max_speed, 'a_max': 0.3}],   # Felix: 0.6 m/s, 5.0 m/s^2
        # Keep its debug speed topics apart from handle mode's topics
        remappings=[('linear_velocity', '/nav_linear_velocity'),
                    ('angular_velocity', '/nav_angular_velocity')],
    )

    controller = Node(
        package='control_system', executable='walker_controller',
        name='walker_controller', output='screen',
        parameters=[{
            'v_max': max_speed,        # Felix: 0.6 m/s
            'w_max': max_turn,         # Felix: 0.55 rad/s
            'goal_tolerance': 0.15,    # Felix: 0.05 m (tighter than SLAM jitter)
            'wheel_radius': 0.1175,
            'walker_width': 0.660,
        }],
        # SAFETY: never let the controller drive the motors directly.
        remappings=[('left_wheel_velocity', '/nav_left_wheel_velocity'),
                    ('right_wheel_velocity', '/nav_right_wheel_velocity')],
    )

    bridge = ExecuteProcess(
        cmd=['python3', os.path.join(HOME, 'nav_bridge.py'), '--ros-args',
             '-p', ['max_forward:=', max_speed],
             '-p', ['max_turn:=', max_turn]],
        output='screen',
    )

    guard = ExecuteProcess(
        cmd=['python3', os.path.join(HOME, 'obstacle_guard.py')],
        output='screen',
        condition=IfCondition(start_guard),
    )

    wheels = Node(
        package='control_system', executable='cmd_vel_to_wheels',
        name='cmd_vel_to_wheels', output='screen',
        remappings=[('input_twist', '/input_twist_safe')],
    )

    return LaunchDescription(args + [
        mapping, planner, ui, trajectory, controller, bridge, guard, wheels,
    ])

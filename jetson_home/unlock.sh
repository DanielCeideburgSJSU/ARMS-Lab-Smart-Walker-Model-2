#!/bin/bash
source /opt/ros/jazzy/setup.bash && ros2 topic pub -w 1 -t 5 /shutdown std_msgs/msg/Bool "{data: false}" >/dev/null && echo "Wheels UNLOCKED."

#!/bin/bash
# Starts the smart walker (agents + handle reader + wheel driver). Wheels start LOCKED.
SRC="source /opt/ros/jazzy/setup.bash && source ~/ros2_walker/install/setup.bash"
pkill -f velocity_publisher; pkill -f cmd_vel_to_wheels
docker stop $(docker ps -q) 2>/dev/null; docker container prune -f >/dev/null; ~/start_agents.sh >/dev/null
echo "Waiting 10 s for the boards to connect - keep hands OFF the handles..."; sleep 10
bash -c "$SRC && ros2 topic pub -w 1 -t 5 /shutdown std_msgs/msg/Bool '{data: true}'" >/dev/null && echo "Wheels LOCKED."
gnome-terminal --tab --title="HANDLES" -- bash -c "$SRC && ros2 run force_torque velocity_publisher; exec bash"
sleep 3
gnome-terminal --tab --title="WHEELS" -- bash -c "$SRC && ros2 run control_system cmd_vel_to_wheels; exec bash"
echo "Walker started. Rest arms until READY (HANDLES tab), then run:  ~/unlock.sh"

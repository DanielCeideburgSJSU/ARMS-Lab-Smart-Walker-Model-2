#!/bin/bash
# guard_on.sh - turn on LiDAR obstacle slow-down/stop. Run AFTER ~/walker_start.sh.
# Starts the LiDAR (if not already running), the obstacle guard, and restarts the
# WHEELS program so it only listens to the guard's (safe) speed commands.
source /opt/ros/jazzy/setup.bash
source ~/ros2_walker/install/setup.bash
ENV='source /opt/ros/jazzy/setup.bash; source ~/ros2_walker/install/setup.bash'

~/lock.sh >/dev/null 2>&1
echo "Wheels locked while switching."

# 1) the WHEELS program's exact command line (keeps all its settings)
PID=$(pgrep -f "lib/control_system/cmd_vel_to_wheels" | head -1)
if [ -z "$PID" ]; then echo "WHEELS program is not running - run ~/walker_start.sh first."; exit 1; fi
CMD=$(tr '\0' ' ' < /proc/$PID/cmdline)
if echo "$CMD" | grep -q input_twist_safe; then
  echo "WHEELS already listens to the guard."
  RESTART_WHEELS=0
else
  RESTART_WHEELS=1
fi

# 2) LiDAR + filter (skip if mapping or LiDAR already running)
if pgrep -f rplidar >/dev/null; then
  echo "LiDAR already running."
else
  gnome-terminal --tab --title=LIDAR -- bash -c "$ENV; ros2 launch ~/lidar_filtered.launch.py; exec bash"
  echo "Starting LiDAR..."
fi

# 3) obstacle guard
pkill -f obstacle_guard.py; sleep 1
gnome-terminal --tab --title=GUARD -- bash -c "$ENV; python3 ~/obstacle_guard.py; exec bash"

# 4) wait for LiDAR data
echo -n "Waiting for LiDAR data"
for i in $(seq 1 12); do
  if timeout 8 ros2 topic echo --once /scan_filtered sensor_msgs/msg/LaserScan --field angle_min >/dev/null 2>&1; then OK=1; break; fi
  echo -n "."
done
echo
if [ -z "$OK" ]; then echo "NO LIDAR DATA after 60 s - check the LIDAR tab. (Without it the walker can only go backward.)"; fi

# 5) WHEELS listens to the guard from now on
if [ "$RESTART_WHEELS" = 1 ]; then
  echo "$CMD --ros-args -r input_twist:=input_twist_safe" > ~/.wheels_guarded_cmd
  kill $PID; sleep 1
  gnome-terminal --tab --title=WHEELS-GUARDED -- bash -c "$ENV; eval \"\$(cat ~/.wheels_guarded_cmd)\"; exec bash"
  echo "WHEELS restarted behind the guard."
fi
sleep 3
echo
echo "GUARD ON. Rest your arms until READY, then:  ~/unlock.sh"

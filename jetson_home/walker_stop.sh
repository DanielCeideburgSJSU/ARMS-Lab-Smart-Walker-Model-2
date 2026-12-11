#!/bin/bash
~/lock.sh; pkill -f velocity_publisher; pkill -f cmd_vel_to_wheels; echo "Walker programs stopped (agents still running)."

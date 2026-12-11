#!/usr/bin/env bash
# Test F step trial.  Usage: bash ~/f_step.sh F-1.0-01 1.0
set -m
NAME=$1; SPEED=$2
OUT="$HOME/tests/$NAME"
source ~/ros2_walker/install/setup.bash
mkdir -p "$HOME/tests"
ros2 bag record --disable-keyboard-controls -o "$OUT" --topics /encoder_data /left_wheel_velocity /right_wheel_velocity < /dev/null &
BAG=$!
# send zeros first so the recorder is already subscribed when the step starts
timeout -s INT 4 ros2 topic pub -r 20 /left_wheel_velocity  std_msgs/msg/Float64 "{data: 0.0}" > /dev/null < /dev/null &
timeout -s INT 4 ros2 topic pub -r 20 /right_wheel_velocity std_msgs/msg/Float64 "{data: 0.0}" > /dev/null < /dev/null &
sleep 5
echo ">>> STEP to $SPEED rad/s"
ros2 topic pub -r 20 /left_wheel_velocity  std_msgs/msg/Float64 "{data: $SPEED}" > /dev/null &
L=$!
ros2 topic pub -r 20 /right_wheel_velocity std_msgs/msg/Float64 "{data: $SPEED}" > /dev/null &
R=$!
sleep 5
kill -INT $L $R
echo ">>> STOP"
sleep 3
kill -INT $BAG
wait $BAG
if [ -f "$OUT/metadata.yaml" ]; then
  echo ">>> Saved $OUT"
  ros2 bag info "$OUT" | grep -E "Duration|Topic:"
else
  echo ">>> NOT SAVED - send Claude the messages above"
fi

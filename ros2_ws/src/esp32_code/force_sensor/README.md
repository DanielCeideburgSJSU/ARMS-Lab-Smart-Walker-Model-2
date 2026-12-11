# micro-ROS Force Sensor (ESP32 + 4x HX711)

Converted from a rosserial Arduino sketch to micro-ROS on PlatformIO.
Publishes `std_msgs/Float32MultiArray` on topic `force_reading` at 50 Hz.
Array order: [LH, LV, RH, RV].

## Build & upload
```
pio run -t upload
```
On first build PlatformIO clones the micro_ros_platformio lib and builds the
micro-ROS static library for the `humble` distro.

## Run the agent (host side)
The board talks to a micro-ROS agent over serial/USB. Start it with the
serial transport on the port your ESP32 enumerates as:

```
# Docker (easiest)
docker run -it --rm -v /dev:/dev --privileged --net=host \
  microros/micro-ros-agent:humble serial --dev /dev/ttyUSB0 -b 115200
```

Then in another terminal:
```
ros2 topic echo /force_reading
```

## Notes / what changed vs rosserial
- `ros::NodeHandle`, `nh.advertise`, `nh.spinOnce()` -> rclc node, publisher,
  and `rclc_executor_spin_some`.
- Publishing is now driven by an `rclc_timer` (50 Hz) instead of a `millis()`
  check in `loop()`. The non-blocking behavior is equivalent.
- The `Float32MultiArray` data is a `__float__Sequence` in rosidl C, so you set
  `.data.data`, `.data.size`, and `.data.capacity` (instead of `data` /
  `data_length` in rosserial).
- Transport defaults to serial over the USB `Serial` at 115200; switch to
  Wi-Fi UDP by changing `board_microros_transport = wifi` in `platformio.ini`
  and using `set_microros_wifi_transports(...)` in `setup()`.

## Switching to Wi-Fi (optional)
In `platformio.ini`: `board_microros_transport = wifi`
In `setup()` replace the serial transport lines with:
```cpp
set_microros_wifi_transports("SSID", "PASSWORD", "AGENT_IP", 8888);
```
And run the agent as `udp4 --port 8888`.

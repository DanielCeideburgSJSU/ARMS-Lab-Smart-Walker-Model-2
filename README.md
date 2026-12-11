# ARMS-Lab-Smart-Walker-Model-2

Code repository for the ARMS Lab Smart Walker 2 (SJSU). It builds on Felix's original
`robotic-walker-SJSU` ROS2 code, adapted for the new walker: CubeMars AK80-64 drive motors,
four HX711 handle load cells on an ESP32, an RPLIDAR A1, and an NVIDIA Jetson as the main computer.

## Layout

| Folder | What it is | Source on the Jetson |
|---|---|---|
| `ros2_ws/src/` | ROS2 (Jazzy) packages: `force_torque`, `control_system`, `path_planning`, `walker_interfaces`, plus `esp32_code/` (PlatformIO firmware for the motor board and the load-cell board) | `~/ros2_walker/src` |
| `jetson_home/` | Scripts, launch files and settings used to run the walker (`walker_start.sh`, `start_agents.sh`, `walker_mapping.launch.py`, `walker_nav.launch.py`, `obstacle_guard.py`, `nav_bridge.py`, `keyboard_drive.py`, `walker_settings.txt`, test and calibration tools) | `~/` |
| `maps/` | Saved SLAM maps (`.pgm` + `.yaml`) | `~/maps` |
| `docs/` | Status notes, hardware findings and code reviews | — |
| `tools/push_from_jetson.sh` | Copies the code above from the Jetson into this repo and pushes it | — |

Third-party packages built from source (`slam_toolbox`, `rplidar_ros`) are not copied; if present,
`third_party.txt` lists their upstream URL and commit.

## Build (on the Jetson)

```bash
mkdir -p ~/ros2_walker && cp -r ros2_ws/src ~/ros2_walker/
cd ~/ros2_walker
colcon build --base-paths src/force_torque src/control_system src/path_planning src/walker_interfaces
source install/setup.bash
```

A second copy of `walker_interfaces` lives in `esp32_code/force_sensor/extra_packages` for the
firmware build, so a plain `colcon build` over all of `src/` fails on the duplicate; build with
`--base-paths` or `--packages-select` as above. `force_torque` is not symlink-installed: rebuild it
after any change.

Every new terminal needs `source ~/ros2_walker/install/setup.bash`.

## Updating this repo from the Jetson

```bash
bash tools/push_from_jetson.sh
```

It clones/pulls this repo to `~/ARMS-Lab-Smart-Walker-Model-2`, copies the current code in,
commits, shows a summary and asks before pushing. GitHub asks for your username and a
personal access token.

## Docs

- `docs/walker-control-status.md` — handle control, safety logic, tuning, load-cell wiring, LiDAR/mapping setup
- `docs/walker-status.md` — motor firmware patches, calibration, obstacle guard, troubleshooting
- `docs/path-planning-review.md` — Felix's navigation stack on the new walker, nav bridge, keyboard driving
- `docs/new-walker-integration-notes.md` — AK80-64 motor and 4-cell load-sensing integration
- `docs/servo-hardware-notes.md` — CubeMars AK80-64 V2 driver hardware

# New Walker Integration Notes — AK80-64 Motors + 4-Cell Load Sensing

**Scope:** the two hardware changes for the new walker — (1) drive motors AK10-9 → AK80-64, still V2 protocol, and (2) force sensing: 1x NI-DAQmx 6-axis F/T sensor → 4x independent load cells (2x 100kg, 2x 200kg) read by an ESP32 over HX711 amplifiers and sent to an Nvidia Jetson. Based on reading the `ros2_walker` codebase (colcon workspace: `control_system`, `path_planning`, `force_torque`, `walker_interfaces`, `esp32_code`) against these two changes. See also `servo-hardware-notes.md` for the V2-vs-V3 driver-board findings, which still apply.

> Historical notes (Sept 2026). Later status — pin map, calibration constants, load-cell sign, micro-ROS agents — is in `walker-control-status.md` and `walker-status.md`.

## 1. Motors: AK10-9 → AK80-64

**Confirmed facts** (CubeMars product pages + the AK Series manual already on file in `servo-hardware-notes.md`):

| | AK10-9 (old) | AK80-64 (new) |
|---|---|---|
| Gear ratio | 9:1 | 64:1 |
| Rated / peak torque | 18 / 48 Nm | 48 / 120 Nm |
| Max commanded speed, output shaft (manual, MIT mode) | ±50.0 rad/s | **±8.0 rad/s** |

The ±8.0 rad/s figure is stated directly in CubeMars' AK Series manual per-model speed-limit table, so it's solid. Pole-pair count (21, same for both, per CubeMars' listed specs) is not independently confirmed from the manual itself — treat it as "probably right, verify before trusting it in firmware."

**What this breaks in the code, concretely:**

- `esp32_code/esp32_motor_control_v2/include/MotorSerialDefinitions.h`:
  ```cpp
  const float RAD_TO_ERPM = 192.3f * 60.0f / 2.0f / 3.14159265f;
  ```
  `192.3` is (pole pairs × gear ratio) for the AK10-9 (21 × 9 ≈ 189, close enough to 192.3 to confirm the structure). For the AK80-64 at 64:1 the equivalent factor is 21 × 64 = **1344** (≈7.1x larger, matching the gear-ratio jump), i.e. the constant should become roughly `1344.0f * 60.0f / 2.0f / 3.14159265f`. **Don't just drop this in and trust it** — the pole-pair count is the unverified part. Calibrate by commanding a small known rad/s, measuring actual output speed (by hand or via the encoder feedback already published on `encoder_data`), and adjusting the constant until commanded and measured speed match.
- `esp32_code/esp32_motor_control_v2/src/main.cpp`, `leftWheelVelocityCallback` / `rightWheelVelocityCallback`: clamps incoming `wheel_velocity` to **±10 rad/s**. That's already above the AK80-64's documented ±8 rad/s output limit — this clamp needs to come down (with margin, e.g. ±6–7 rad/s) *before* first power-up, independent of whatever the final ERPM constant turns out to be. This is the one change that actually matters for not damaging the new actuators on first test.
- Standard CubeMars calibration (Upper Computer software, V1.x tool per the V2 hardware confirmed in `servo-hardware-notes.md`) still needs to be run per motor for the new AK80-64 units — new actuators, new calibration, regardless of firmware.
- Everything downstream of `left_wheel_velocity` / `right_wheel_velocity` (`cmd_vel_to_wheels.py`, `walker_controller_frame.py`, `AFO.py`/`AFO_reverse.py`) works in wheel rad/s and m/s and doesn't reference motor-specific constants — no changes needed there, but `max_linear_velocity` / `max_angular_velocity` limits set upstream (in `VelocityCalculator`, currently 1.8 m/s / 1.2 rad/s) may now be unreachable/unsafe given the AK80-64's much lower top output speed. Worth sanity-checking once wheel radius and the new speed ceiling are known.

**Update (2026-09-17): both motors calibrated and confirmed.** Per `SETUP_INSTRUCTIONS.pdf` (the team's consolidated bring-up checklist, packaged alongside updated firmware/code in `new_walker_setup2.zip`): both AK80-64 units read **Encoder Ratio 21, Position control Gear Division 64** from the Upper Computer tool — identical on both, confirming the `RAD_TO_ERPM` derivation above (21 × 64 = 1344) is correct, not just "probably right." The shipped firmware in that zip has `RAD_TO_ERPM = 1344.0f * 60.0f / 2.0f / 3.14159265f` and the wheel-velocity clamp lowered to ±6 rad/s already applied — ready to flash, not yet flashed as of this note. Still needs the empirical commanded-vs-measured speed check at bring-up (checklist item 3 / Phase 6) before trusting it fully.

**Update (2026-09-19): confirmed against Felix's original repo.** Felix's own `esp32_motor_control_v2/src/main.cpp` and `MotorSerialDefinitions.h` (from `robotic-walker-SJSU-main.zip`, his original GitHub repo) are byte-for-byte identical to the "old"/AK10-9 version already diffed against in this doc — `RAD_TO_ERPM = 192.3f`, UART1 (left) on TX2/RX4, UART2 (right) on TX17/RX16, ±10 rad/s clamp. So the AK10-9→AK80-64 diff work done earlier in this project was working from the correct, complete baseline. His repo also has two other motor-firmware variants not otherwise seen: `esp32_motor_control_v3` (functionally identical to v2, just different float-literal style) and `esp32_motor_control_mixed` (adds a per-motor `M1_PROTOCOL`/`M2_PROTOCOL` selector, suggesting support for driving two different motor protocols simultaneously — not currently used, not investigated further). There's also `esp32_code/rm_uart_control_ros_2/`, a `.ino` sketch using `micro_ros_arduino` (Arduino IDE) rather than PlatformIO — an older pre-port version, not part of the current stack.

## 2. Force sensing: 1x NI-DAQmx sensor → 4x HX711 load cells

**Physical layout (confirmed):** per the team's spec and the SJSU HRI structural-design paper ("Structural Design, Analysis, and Fabrication of Assistive Robotic Device for Elderly Population," Tran & Sharifi) — each handle sits on a linear bearing rail with two mechanically-isolated single-axis load cells: an `F_x` (horizontal, 100kg-rated) cell that only sees fore-aft push/pull along the rail, and an `F_z` (vertical, 200kg-rated) cell that only sees the downward/lifting load, decoupled so neither creates a bending moment on the other. That matches `[LH, LV, RH, RV]` exactly: LH/RH are the two 100kg horizontal cells, LV/RV are the two 200kg vertical cells.

**Control mapping (as first specified, Sept 2026):**
- Push down on both handles → forward. Pull both up → backward. (Uses the average of LV, RV.)
- Push down harder on the right handle only → turn left, and vice versa. (Uses the difference RV − LV.)
- Horizontal (LH/RH) forces are **not** part of the drive mapping — the team's intent is gait/leaning analysis. Felix's actual gait-analysis node (`control_system/cadence_analyzer.py`) estimates cadence from **LiDAR leg-clustering only** (`/scan_filtered` → DBSCAN/KMeans → FFT), not from the force sensor at all.
- *Superseded in October:* the walker now uses per-side handle control from the horizontal cells, with the vertical cells for presence detection and the weight-shift guard — see `walker-control-status.md`.

**force_torque rewrite:** `force_torque/force_torque/{sensor_utils.py, calibration.py, velocity_calculator.py, velocity_publisher.py}` were rewritten to:
- Subscribe to `force_reading` instead of polling `nidaqmx.Task()` — no more NI DAQ dependency.
- Drop the old 6×6 `Fx,Fy,Fz,Tx,Ty,Tz` calibration matrix in favor of a simple per-channel offset/sign/trim step.
- Republish the same `linear_velocity` / `angular_velocity` / `input_twist` topics, so nothing downstream (`cmd_vel_to_wheels.py`, `walker_controller_frame.py`, `AFO.py`/`AFO_reverse.py`) needs to change. The old `force_torque` debug topic is renamed to `handle_forces` (now carries `[LH,LV,RH,RV]`).

**Pin mapping history:** Felix's original `esp32_code/force_sensor/src/main.cpp` (labeled `// --- ARMS LAB PIN MAPPING ---`) had LV 22/23, LH 18/19, RV 4/5, RH 21/17 (DT/SCK). Reassigned in Sept 2026 to avoid GPIO 5 (a boot-strapping pin) and give each channel a fully independent DT+SCK pair. Current map: see `walker-control-status.md`. Each channel has its own dedicated SCK pin because the `bogde/HX711` library bit-bangs each channel's full read cycle independently; sharing one SCK across chips would scramble the other channels' gain-select/conversion state.

## 3. Compute platform: laptop → Jetson

- Removing `nidaqmx` also removes the only laptop-only Python dependency.
- There are **two ESP32 boards** (motor controller, force sensor). Felix's `walker_interfaces/launch/full_stack.launch.py` only starts a single `micro_ros_agent` node; the new walker needs two serial agents (one per `/dev/ttyUSBx`). WiFi transport was ruled out by the team ("needs to be usb cables"). On the Jetson the agents run as Docker containers started by `start_agents.sh`.
- **The Jetson's USB-serial (CH340/`ch341`) kernel driver was missing** from NVIDIA's L4T kernel (`6.8.12-1021-tegra`). Fixed 2026-09-19 by building `drivers/usb/serial/ch341.c` from upstream Linux source against `nvidia-l4t-kernel-headers`, installing it into `/lib/modules/.../kernel/drivers/usb/serial/`, and registering it via `depmod` + `/etc/modules-load.d/ch341.conf`.

## 4. Felix's original documentation & repo

- **`Robotic Walker Documentation Helper.odt`** — Felix's write-up: LiDAR + 2 drive motors, nonholonomic base; five functional systems (force-only control, LiDAR+force local avoidance, two global-path-planning variants, primitive gait analysis); dependencies (`slam_toolbox`, `rplidar_ros` for an RPLIDAR A1); motor setup (CubeMars Upper Computer calibration is crucial; UART limited to 2 motors/ESP32; CAN had noise issues); citations: controller — Kanayama et al., "A stable tracking control method for an autonomous mobile robot"; trajectory generation — Triggs, "Motion Planning for Nonholonomic Vehicles"; path planning — Koenig & Likhachev, D* Lite. **It describes an older ROS1/Noetic iteration**; the current code is ROS2, so its run commands don't apply.
- **`robotic-walker-SJSU-main.zip`** — Felix's original GitHub repo. The Jetson copy is newer and is the baseline for this repo.

## 5. HX711 wiring/noise diagnostics (2026-09-26)

**Physical setup:** green HX711 breakout boards, ESP32 dev board, no logic-level shifter. Load cells are 4-wire (E+/E−/S+/S−, red/black/green/white) plus a yellow shield/drain wire.

**Likely noise causes, most to least likely:** green HX711 board excitation regulation at 3.3 V; breadboard/Dupont contact resistance and EMI pickup; ESP32 radio current spikes; mechanical mounting; no software glitch rejection.

**Mitigations:** decoupling capacitors (10–100 µF + 100 nF) at each HX711; twist DT+SCK pairs and each load-cell bundle, keeping digital and analog bundles apart; short runs; star ground; yellow shield wire to ground at the ESP32 end only; move from breadboard to screw terminals / soldered protoboard / PCB; discard sentinel raw values (`0`, `-8388608`) and average or EMA-filter readings in firmware.

## 6. Alternative ADC considered: NAU7802 (not adopted)

The NAU7802 generates its own excitation reference (fixing the HX711 3.3 V issue) but has a fixed I2C address (0x2A), so four modules need an I2C multiplexer (e.g. TCA9548A) or separate software I2C buses — a firmware rewrite and rewiring. Revisit only if HX711 noise can't be fixed.

## Sources

- [AK80-64 KV80 Robotic Actuator — CubeMars](https://www.cubemars.com/product/ak80-64-kv80-robotic-actuator.html)
- [AK10-9 V2.0 KV100 Robotic Actuator — CubeMars](https://www.cubemars.com/product/ak10-9-v2-0-kv100-robotic-actuator.html)
- AK Series Module Driver User Manual (see `servo-hardware-notes.md`)
- Q. Tran & M. Sharifi, "Structural Design, Analysis, and Fabrication of Assistive Robotic Device for Elderly Population," San José State University
- [Adafruit NAU7802 24-Bit ADC — Learn guide](https://learn.adafruit.com/adafruit-nau7802-24-bit-adc-stemma-qt-qwiic?view=all)

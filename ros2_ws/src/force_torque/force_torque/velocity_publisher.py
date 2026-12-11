#!/usr/bin/env python3
"""Load-cell driven velocity publisher node.

Subscribes to the 4-cell handle load-cell readings published by the ESP32
force-sensor firmware (`esp32_code/force_sensor`, topic `force_reading`,
`walker_interfaces/HandleForces` -- a fixed float32[4] array ordered
[LH, LV, RH, RV], already in Newtons), computes user-intent linear and
angular velocities, and publishes them for the rest of the control stack.

Note (2026-09-19): originally this was `std_msgs/Float32MultiArray`, but
that type's nested unbounded `layout.dim[]` (a sequence of structs each
containing an unbounded string) caused a reliable
`NotEnoughMemoryException` in the micro-ROS agent on every first publish,
regardless of how the ESP32 side allocated memory for it -- a known rough
edge in micro-ROS's CDR size handling for that kind of nested-unbounded
message, not something fixable from the firmware alone. Switched to a
custom message with a fixed-size array instead, which has no dynamic
sequences at all and sidesteps the whole issue.

Replaces the old NI-DAQmx-based 6-axis force/torque node -- that hardware
(a single strain-gauge F/T sensor read through a National Instruments DAQ
over USB to a laptop) is gone; there's no DAQ task to poll anymore. This
node is event-driven off `force_reading` instead of polling on a timer.

Steering convention (per the team's design spec, confirmed 2026-09):
- Pushing down on both handles -> forward. Pulling both up -> backward.
- Pushing down harder on the right handle only -> turn left, and vice versa.
- Horizontal (LH/RH) forces are captured and republished on `handle_forces`
  but are NOT used to drive the walker here -- reserved for gait/leaning
  analysis. If that's wrong, this is the node to change.

Everything downstream (`cmd_vel_to_wheels`, `walker_controller_frame`,
`AFO`/`AFO_reverse`) only consumes `linear_velocity` / `angular_velocity` /
`input_twist`, so it does not need to change for this hardware swap.

ROS parameters:
- `calibration_samples` (int, default 100): number of `force_reading`
    messages (at the ESP32's fixed 50 Hz) averaged at startup to zero the
    load cells. Keep the handles unloaded until calibration finishes.
- `deadzone_newtons` (float, default 15.0): UNVERIFIED placeholder -- retune
    against real handle-push forces.
- `ramp_slope` (float, default 0.02): UNVERIFIED placeholder -- (m/s or
    rad/s) commanded per Newton beyond the deadzone.
- `max_linear_velocity` (float, default 0.8), `max_angular_velocity`
    (float, default 0.8): sized to roughly match the AK80-64's output speed
    ceiling (~8 rad/s per the CubeMars manual) at a ~0.12 m wheel radius --
    re-check against the actual wheel radius and the firmware's velocity
    clamp once both are finalized.

ROS topics:
- Subscribes: `force_reading` (`walker_interfaces/HandleForces`, [LH, LV, RH, RV])
- Publishes: `linear_velocity` (`std_msgs/Float64`), `angular_velocity` (`std_msgs/Float64`)
- Publishes: `input_twist` (`geometry_msgs/Twist`)
- Publishes: `handle_forces` (`std_msgs/Float64MultiArray`) -- filtered,
    calibrated [LH, LV, RH, RV], for logging and future gait-analysis
    consumers. (Renamed from the old `force_torque` topic, which carried a
    6-element [Fx,Fy,Fz,Tx,Ty,Tz] vector that no longer exists -- nothing
    in this codebase subscribed to it, so the rename is safe, but update
    any rqt/rosbag configs that referenced the old name.)
"""

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray
from geometry_msgs.msg import Twist
from walker_interfaces.msg import HandleForces

from force_torque.sensor_utils import to_array, apply_offset
from force_torque.calibration import calibrated
from force_torque.velocity_calculator import VelocityCalculator


class VelocityPublisherNode(Node):
    def __init__(self):
        super().__init__('velocity_publisher')
        self.declare_parameter('calibration_samples', 100)
        self.declare_parameter('deadzone_newtons', 15.0)
        self.declare_parameter('ramp_slope', 0.007)
        self.declare_parameter('k1', 40.0)
        self.declare_parameter('k2', 60.0)
        self.declare_parameter('fz_threshold', 10.0)
        self.declare_parameter('fx_deadzone', 3.0)
        self.declare_parameter('crosstalk_l', 0.0)
        self.declare_parameter('crosstalk_r', 0.0)
        self.declare_parameter('max_linear_velocity', 0.3)
        self.declare_parameter('max_angular_velocity', 0.5)

        self.pub_linear_velocity = self.create_publisher(Float64, 'linear_velocity', 2)
        self.pub_angular_velocity = self.create_publisher(Float64, 'angular_velocity', 2)
        self.pub_input_twist = self.create_publisher(Twist, 'input_twist', 3)
        self.pub_handle_forces = self.create_publisher(Float64MultiArray, 'handle_forces', 2)

        self.create_subscription(HandleForces, 'force_reading', self._force_reading_cb, 10)

        self.velocity_calculator = VelocityCalculator(
            max_linear_velocity=self.get_parameter('max_linear_velocity').get_parameter_value().double_value,
            max_angular_velocity=self.get_parameter('max_angular_velocity').get_parameter_value().double_value,
            deadzone_newtons=self.get_parameter('deadzone_newtons').get_parameter_value().double_value,
            ramp_slope=self.get_parameter('ramp_slope').get_parameter_value().double_value,
            k1=self.get_parameter('k1').get_parameter_value().double_value,
            k2=self.get_parameter('k2').get_parameter_value().double_value,
            fz_threshold=self.get_parameter('fz_threshold').get_parameter_value().double_value,
            fx_deadzone=self.get_parameter('fx_deadzone').get_parameter_value().double_value,
            crosstalk_l=self.get_parameter('crosstalk_l').get_parameter_value().double_value,
            crosstalk_r=self.get_parameter('crosstalk_r').get_parameter_value().double_value,
        )

        self.calibration_length = self.get_parameter('calibration_samples').get_parameter_value().integer_value
        self.is_calibrating = True
        self.calibration_data = []
        self.initial_offset = None
        self.input_twist = Twist()

        self.get_logger().info(
            f"Waiting for {self.calibration_length} force_reading samples to zero the load "
            "cells. Keep both handles unloaded until calibration finishes."
        )

    def _force_reading_cb(self, msg):
        """Handle one `force_reading` message (~50 Hz from the ESP32)."""
        try:
            raw = to_array(msg.data)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return

        current_time = self.get_clock().now().nanoseconds / 1e9

        if self.is_calibrating:
            self.calibration_data.append(raw)
            if len(self.calibration_data) >= self.calibration_length:
                self._finish_calibration()
            elif len(self.calibration_data) % 20 == 0:
                self.get_logger().info(
                    f"Calibrating... {len(self.calibration_data)}/{self.calibration_length}")
            return

        handle_forces = calibrated(apply_offset(raw, self.initial_offset))
        self.get_logger().info(
            f"Handle forces [LH,LV,RH,RV]: {np.round(handle_forces, 2)}", throttle_duration_sec=1.0)

        self.velocity_calculator.update_recent_readings(handle_forces)
        self.velocity_calculator.check_for_resting_state(current_time)

        linear_velocity = self.velocity_calculator.compute_linear_velocity()
        angular_velocity = self.velocity_calculator.compute_angular_velocity()

        if self.velocity_calculator.resting_state_detected:
            linear_velocity = 0.0
            angular_velocity = 0.0

        self.get_logger().info(
            f"Linear velocity: {linear_velocity:.3f}, Angular velocity: {angular_velocity:.3f}",
            throttle_duration_sec=1.0)

        self.input_twist.linear.x = float(linear_velocity)
        self.input_twist.angular.z = float(angular_velocity)

        self.pub_linear_velocity.publish(Float64(data=float(linear_velocity)))
        self.pub_angular_velocity.publish(Float64(data=float(angular_velocity)))
        self.pub_input_twist.publish(self.input_twist)
        self.pub_handle_forces.publish(Float64MultiArray(data=handle_forces.tolist()))

    def _finish_calibration(self):
        self.initial_offset = np.mean(self.calibration_data, axis=0)
        zeroed = [apply_offset(r, self.initial_offset) for r in self.calibration_data]
        calibrated_samples = [calibrated(z) for z in zeroed]
        self.velocity_calculator.calculate_initial_threshold(calibrated_samples)
        self.is_calibrating = False
        self.get_logger().info(
            f"Calibration complete (offset={np.round(self.initial_offset, 2)}). Switching to RUNNING.")


def main(args=None):
    rclpy.init(args=args)
    node = VelocityPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

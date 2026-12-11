#!/usr/bin/env python3
"""
Local obstacle avoidance controller for a differential-drive walker.

This ROS node blends user-provided velocity commands with simple reactive
avoidance using LiDAR scan ranges. It scales forward speed based on the
nearest obstacle in a forward window and introduces a yaw bias to steer
away from the closer side.

Topics:
- Subscribes: `/scan_filtered` (sensor_msgs/LaserScan), `/odom` (nav_msgs/Odometry),
    `/input_twist` (geometry_msgs/Twist)
- Publishes: `/left_wheel_velocity` (std_msgs/Float64), `/right_wheel_velocity`
    (std_msgs/Float64), `/corrected_twist` (geometry_msgs/Twist),
    `/local_avoid_log` (walker_interfaces/Float32MultiArrayStamped)
"""
import rclpy
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import qos_profile_sensor_data
import math
from typing import List, Tuple
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
from walker_interfaces.msg import Float32MultiArrayStamped

class WalkerController(Node):
    """Blend user commands with LiDAR-based local obstacle avoidance.

        General behavior:
        - Subscribes to `/scan_filtered` (`sensor_msgs/LaserScan`), `/odom` (`nav_msgs/Odometry`),
            and `/input_twist` (`geometry_msgs/Twist`).
        - Computes forward speed scaling and yaw avoidance bias from LiDAR ranges.
        - Blends avoidance with user intent, smooths outputs, and converts to wheel speeds.
        - Publishes left/right wheel velocities and a corrected body twist.

        Attributes:
        - wheel_base: Distance between wheels (meters).
        - wheel_radius: Wheel radius (meters).
        - safe_distance: Minimum desired clearance in forward sector (meters).
        - buffer_distance: Distance range over which speed scales 0..1.
        - smoothing_factor: EMA factor for velocity smoothing.
        - turning_safe_distance: Minimum side clearance for turning bias.
        - turning_buffer_distance: Range over which angular bias scales.
        - v_user, omega_user: Latest user commands.
        - v_current: Current linear velocity from odometry.
        - scan_ranges: Latest LiDAR range vector.
        - v_smoothed, omega_smoothed: Smoothed outputs.
        - alpha_log, alpha_omega_log, d_min_log, left_min_log, right_min_log: Logging fields.
        - log_array: Stamped float array for logging.
        - left_pub, right_pub, cmd_pub, log_pub: ROS publishers.
        """
    def __init__(self) -> None:
        super().__init__("walker_controller")

        # Parameters
        self.declare_parameter("wheel_base", 0.660)
        self.declare_parameter("wheel_radius", 0.1175)
        self.declare_parameter("safe_distance", 0.5)
        self.declare_parameter("buffer_distance", 0.7)
        self.declare_parameter("smoothing_factor", 0.2)
        self.declare_parameter("turning_safe_distance", 0.4)
        self.declare_parameter("turning_buffer_distance", 0.7)
        self.wheel_base: float = self.get_parameter("wheel_base").value
        self.wheel_radius: float = self.get_parameter("wheel_radius").value
        self.safe_distance: float = self.get_parameter("safe_distance").value
        self.buffer_distance: float = self.get_parameter("buffer_distance").value
        self.smoothing_factor: float = self.get_parameter("smoothing_factor").value 
        self.turning_safe_distance: float = self.get_parameter("turning_safe_distance").value
        self.turning_buffer_distance: float = self.get_parameter("turning_buffer_distance").value

        # State
        self.v_user: float = 0.0
        self.omega_user: float = 0.0
        self.v_current: float = 0.0
        self.scan_ranges: List[float] = []

        # Smoothed outputs
        self.v_smoothed: float = 0.0
        self.omega_smoothed: float = 0.0

        self.alpha_log: float = 0.0
        self.alpha_omega_log: float = 0.0
        self.d_min_log: float = 0.0
        self.left_min_log: float = 0.0
        self.right_min_log: float = 0.0
        self.log_array: Float32MultiArrayStamped = Float32MultiArrayStamped()

        # Subscribers
        self.scan_sub = self.create_subscription(LaserScan, "/scan_filtered", self.scan_cb, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.twist_sub = self.create_subscription(Twist, "/input_twist", self.twist_cb, 10)

        # Publishers
        self.left_pub: Publisher = self.create_publisher(Float64, "/left_wheel_velocity", 10)
        self.right_pub: Publisher = self.create_publisher(Float64, "/right_wheel_velocity", 10)
        self.cmd_pub: Publisher = self.create_publisher(Twist, "/corrected_twist", 10)
        self.log_pub: Publisher = self.create_publisher(Float32MultiArrayStamped, "/local_avoid_log", 3)

        self.timer_callback = self.create_timer(0.05, self.run)  # 20 Hz

    def scan_cb(self, msg: LaserScan) -> None:
        """Subscriber callback: store latest LiDAR ranges from `/scan_filtered`.

        Parameters:
        - msg: Incoming `sensor_msgs/LaserScan` message.

        ROS topics:
        - Subscribes: `/scan_filtered` (`sensor_msgs/LaserScan`)

        Returns:
        - None. Side-effect: updates `self.scan_ranges`.
        """
        self.scan_ranges = msg.ranges

    def odom_cb(self, msg: Odometry) -> None:
        """Subscriber callback: update current velocity from `/odom`.

        Parameters:
        - msg: `nav_msgs/Odometry`; uses `twist.twist.linear.x`.

        ROS topics:
        - Subscribes: `/odom` (`nav_msgs/Odometry`)

        Returns:
        - None. Side-effect: sets `self.v_current`.
        """
        vx = msg.twist.twist.linear.x
        self.v_current = vx

    def twist_cb(self, msg: Twist) -> None:
        """Subscriber callback: store latest user input twist from `/input_twist`.

        Parameters:
        - msg: `geometry_msgs/Twist` with `linear.x` and `angular.z`.

        ROS topics:
        - Subscribes: `/input_twist` (`geometry_msgs/Twist`)

        Returns:
        - None. Side-effect: updates `self.v_user` and `self.omega_user`.
        """
        self.v_user = msg.linear.x
        self.omega_user = msg.angular.z

    def compute_avoidance(self) -> Tuple[float, float]:
        """Compute blended velocity commands with obstacle avoidance.

                Behavior:
                - If no ranges, returns the user commands unchanged.
                - Uses a forward sector (~15°) to find nearest obstacle `d_obs`.
                - Scales forward velocity by `alpha` based on `safe_distance` and `buffer_distance`.
                - Computes side minima and derives an angular avoidance bias.
                - Blends with user angular command and returns `(v, omega)`.

                Returns:
                - Tuple `(v, omega)` in SI units.
                """
        v = self.v_user
        omega = self.omega_user

        if not self.scan_ranges:
            return v, omega
        scan = self.scan_ranges
        n = len(scan)
        if n == 0:
            return v, omega
        # Forward sector (±15°)
        center = n // 2
        window = int(0.125 * n)  # ~15° window
        forward_ranges = [r for r in scan[center-window:center+window] if not math.isinf(r)]
        if not forward_ranges:
            return v, omega

        d_obs = min(forward_ranges)
        self.d_min_log = d_obs
        # Speed scaling α
        alpha = (d_obs - self.safe_distance) / self.buffer_distance
        alpha = max(0.0, min(1.0, alpha))
        self.alpha_log = alpha
        if self.v_user <= 0:
            v = self.v_user
        else:
            v = alpha * self.v_user

        # Side sectors: exclude the forward window so a front obstacle does not
        # dominate the left/right balance and cause spurious steering.
        left_ranges  = [r for r in scan[center + window:] if not math.isinf(r) and r > 0]
        right_ranges = [r for r in scan[:center - window]  if not math.isinf(r) and r > 0]
        left_min  = min(left_ranges,  default=float("inf"))
        right_min = min(right_ranges, default=float("inf"))
        self.left_min_log  = left_min
        self.right_min_log = right_min

        if left_min < right_min:
            omega_avoid = -0.5  # steer right
            alpha_omega = max(0.0, min(1.0,
                (left_min - self.turning_safe_distance) / self.turning_buffer_distance))
        else:
            omega_avoid = 0.5   # steer left
            alpha_omega = max(0.0, min(1.0,
                (right_min - self.turning_safe_distance) / self.turning_buffer_distance))
        self.alpha_omega_log = alpha_omega
        # alpha_omega = 1 → no side obstacle, use user command
        # alpha_omega = 0 → obstacle at safe_distance, full avoidance
        omega = alpha_omega * self.omega_user + (1.0 - alpha_omega) * omega_avoid
        return v, omega

    def smooth(self, new_val: float, prev_val: float) -> float:
        """Exponential moving average with `self.smoothing_factor`.

        Parameters:
        - new_val: New value to incorporate.
        - prev_val: Previous smoothed value.

        Returns:
        - Smoothed value.
        """
        return (1 - self.smoothing_factor) * prev_val + self.smoothing_factor * new_val

    def twist_to_wheels(self, v: float, omega: float) -> Tuple[float, float]:
        """Convert body twist `(v, omega)` to left/right wheel angular speeds.

        Parameters:
        - v: Body forward speed (m/s).
        - omega: Body yaw rate (rad/s).

        Returns:
        - Tuple `(v_left, v_right)` wheel angular speeds (rad/s).
        """
        v_left = (v - (self.wheel_base / 2.0) * omega) / self.wheel_radius
        v_right = (v + (self.wheel_base / 2.0) * omega) / self.wheel_radius
        return v_left, v_right

    def run(self) -> None:
        """Main loop: compute, smooth, convert, and publish outputs at 20 Hz.

        Behavior:
        - Reads the latest `/scan_filtered`, `/odom`, and `/input_twist` inputs via callbacks.
        - Computes avoidance-blended `(v, omega)`, applies smoothing, converts to wheel speeds,
            and publishes outputs.
        - Publishes corrected `geometry_msgs/Twist` and a logging array.

        ROS topics:
        - Publishes: `/left_wheel_velocity` (`std_msgs/Float64`), `/right_wheel_velocity` (`std_msgs/Float64`),
            `/corrected_twist` (`geometry_msgs/Twist`), `/local_avoid_log` (`path_planning/Float32MultiArrayStamped`).

        Returns:
        - None. Side-effect: publishes control outputs continuously.
        """
        self.log_array.stamp = self.get_clock().now().to_msg()
        v, omega = self.compute_avoidance()

        # Apply smoothing
        self.v_smoothed = self.smooth(v, self.v_smoothed)
        self.omega_smoothed = self.smooth(omega, self.omega_smoothed)

        # Convert to wheel velocities
        v_left, v_right = self.twist_to_wheels(self.v_smoothed, self.omega_smoothed)
        self.get_logger().info(f"User cmd: v={self.v_user:.2f}, omega={self.omega_user:.2f}", throttle_duration_sec=1.0)
        # Publish wheel velocities
        self.left_pub.publish(Float64(data=v_left))
        self.right_pub.publish(Float64(data=v_right))

        # Publish corrected Twist for visualization/logging
        twist_msg = Twist()
        twist_msg.linear.x = self.v_smoothed
        twist_msg.angular.z = self.omega_smoothed
        self.cmd_pub.publish(twist_msg)
        self.log_array.data.data = [self.v_user,self.omega_user,v,omega,self.v_smoothed,self.omega_smoothed,self.alpha_log,self.alpha_omega_log,self.d_min_log,self.left_min_log,self.right_min_log]
        self.log_pub.publish(self.log_array)

def main(args=None):
    rclpy.init(args=args)
    walker_controller = WalkerController()
    try:
        rclpy.spin(walker_controller)
    except KeyboardInterrupt:
        pass
    finally:
        walker_controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    
if __name__ == "__main__":
    main()
#!/usr/bin/env python3
"""Timed Path-Following Controller for the walker robot (map frame).

This ROS node consumes a timed `nav_msgs/Path` (poses stamped in the `map`
frame), computes local posture errors via TF (`map→base_footprint`), and
applies feedback linearization with feedforward derived from successive path
pose stamps. It publishes left/right wheel angular velocities for a
differential-drive walker.

ROS topics:
- Subscribes: `nav_path` (`nav_msgs/Path`) — timed path in `map` frame
- Publishes: `left_wheel_velocity` (`std_msgs/Float64`),
                         `right_wheel_velocity` (`std_msgs/Float64`),
                         `/controller_log` (`path_planning/Float32MultiArrayStamped`, optional)

Notes:
- Uses TF2 to transform poses and to obtain posture errors in the local frame.
- The controller blends feedforward `(v_ref, w_ref)` from stamped poses with a
    feedback term parameterized by gains `(K1, K2, K3)`.
"""

import rclpy 
from rclpy.node import Node
from rclpy.time import Time, Duration
from rclpy.publisher import Publisher
from rclpy.time import Time
from copy import deepcopy
from typing import List, Tuple
from std_msgs.msg import Float64, Float32MultiArray
from nav_msgs.msg import Path as RosPath
from geometry_msgs.msg import PoseStamped
from walker_interfaces.msg import Float32MultiArrayStamped
import tf2_geometry_msgs
import numpy as np
import tf2_ros

class Controller(Node):
    """Track a timed `nav_msgs/Path` and output wheel speeds.

    General behavior:
    - Subscribes to `nav_path` and stores the incoming `PoseStamped` sequence.
    - Uses TF2 to compute local posture error relative to the next target pose.
    - Computes feedforward twist between successive stamped poses and blends
        feedback via gains K1, K2, K3 to generate walker commands.
    - Publishes left/right wheel angular velocities.

    Attributes:
    - wheel_radius: Wheel radius in meters.
    - walker_width: Track width (meters) of the walker.
    - reference_posture: `[x, y, yaw]` target in local/global terms.
    - reference_velocity: `[v_ref, w_ref]` feedforward twist.
    - posture: Current global posture `[x, y, yaw]` (if used).
    - error_posture: Current local error `[x_err, y_err, yaw_err]`.
    - left_wheel_pub, right_wheel_pub: publishers for wheel speeds.
    - path_sub: subscriber to `nav_path`.
    - tf_buffer, tf_listener: TF2 utilities for transforms.
    - ts: sample period for the controller loop.
    - poses: list of `PoseStamped` representing the target path.
    - pose_index: current index along `poses` used for tracking.
    - path_active: flag indicating a path has been received.
    - log_pub, log_data: optional controller logging publisher/data.
    """
    def __init__(self):
        super().__init__("CL_Controller")
        #Parameters
        self.declare_parameter('wheel_radius',0.1175)  # m
        self.declare_parameter('walker_width',0.660)  # m
        self.declare_parameter('ts',0.01)             # s
        self.declare_parameter('debug',False)         # debug flag
        self.declare_parameter('logging',False)         # logging flag
        self.declare_parameter('controller_gains',[0.5,0.7,0.7]) # K1,K2,K3
        self.declare_parameter('v_max',0.6)          # m/s
        self.declare_parameter('w_max',0.55)         # rad/s
        self.declare_parameter('goal_tolerance',0.05) # m

        self.ctrl_gains = self.get_parameter('controller_gains').value
        self.v_max = self.get_parameter('v_max').value
        self.w_max = self.get_parameter('w_max').value
        self.reference_posture: List[float] = [0,0,0]
        self.reference_velocity: List[float] = [0,0]
        self.posture: List[float] = [0,0,0]
        self.error_posture: List[float] = [0,0,0]
        self.wheel_radius: float = self.get_parameter('wheel_radius').value
        self.walker_width: float = self.get_parameter('walker_width').value
        self.goal_tolerance: float = self.get_parameter('goal_tolerance').value
        self.reference_received = self.publishing = False
        self.left_wheel_pub: Publisher = self.create_publisher(Float64, "left_wheel_velocity", 10)
        self.right_wheel_pub: Publisher = self.create_publisher(Float64, "right_wheel_velocity", 10)
        # New: subscribe to nav_msgs/Path containing timed PoseStamped in map frame
        self.path_sub = self.create_subscription(RosPath, "nav_path", self.path_update, 10)
        # (Optional) legacy trajectory subscriber can be removed when deprecated
        # self.reference_sub = rospy.Subscriber("trajectory",Float32MultiArray,self.reference_update)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer,node=self)
        self.ts: float = self.get_parameter('ts').value
        self.time = self.get_clock().now()
        self.debug = self.get_parameter('debug').value
        # Path following state
        self.poses: List[PoseStamped] = []
        self.pose_index: int = 0
        self.path_active: bool = False
        self.reference_stamp = self.get_clock().now()
        #Logging
        self.log_data: Float32MultiArrayStamped = Float32MultiArrayStamped()
        self.log_data.data.data = [0,0,0,0,0,0,0,0]
        self.log_pub: Publisher = self.create_publisher(Float32MultiArrayStamped, "/controller_log", 3)
        self.logging = self.get_parameter('logging').value
        self._last_tf_warn_ns = 0
        self._last_tf_error_ns = 0
        # TF watchdog: no successful map→base_footprint lookup within this
        # window stops the wheels rather than steering from a stale posture.
        self.declare_parameter('tf_timeout', 0.5)  # s
        self._tf_timeout_ns = int(self.get_parameter('tf_timeout').value * 1e9)
        self._last_posture_update_ns = None
        #Initialize
        self.left_wheel_pub.publish(Float64(data=0.0))
        self.right_wheel_pub.publish(Float64(data=0.0))
        self.main_loop = self.create_timer(self.ts,self.run)

    def local_posture_error(self, stamped_pose: PoseStamped) -> None:
        """Compute posture error in the robot's local frame.

        Args:
        - stamped_pose: target `PoseStamped` (map frame) to track.

        Behavior:
        - Transforms the target pose into `base_footprint` using TF.
        - Sets `error_posture = [x_err, y_err, yaw_err]` in local coordinates.
        """
        # Build reference pose in map frame with the target stamp
        pose_copy = deepcopy(stamped_pose)
        pose_copy.header.stamp = Time(clock_type=self.get_clock().clock_type)
        try:
            ps_base = self.tf_buffer.transform(pose_copy, "base_footprint",Duration(seconds=0.0))
            x_err = float(ps_base.pose.position.x)
            y_err = float(ps_base.pose.position.y)
            th_err = self.quat_to_yaw(ps_base.pose.orientation)
            self.error_posture = [float(x_err), float(y_err), float(th_err)]
        except Exception as error:
            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self._last_tf_error_ns >= int(1e9):
                self.get_logger().error(str(error))
                self._last_tf_error_ns = now_ns
    
    def angle_difference(self, angle1: float, angle2: float) -> float:
        """Smallest signed difference between two angles in radians.

        Parameters:
        - angle1: First angle in radians.
        - angle2: Second angle in radians.

        Returns:
        - Difference `angle1 - angle2` wrapped to (-pi, pi].
        """
        diff = (angle1-angle2)%(2*np.pi)
        if diff > np.pi:
            diff -= 2*np.pi
        return diff

    def path_update(self, msg: RosPath) -> None:
        """Handle incoming timed path and prepare tracking state.

        Parameters:
        - msg: `nav_msgs/Path` containing `PoseStamped` entries in the `map` frame.

        Behavior:
        - Saves `msg.poses` to `self.poses` and sets `path_active=True`.
        - Initializes `pose_index` at the waypoint nearest the robot, so
          waypoints behind the robot can never freeze the advance logic
          (its overshoot window only covers waypoints within 0.5 m).

        ROS topics:
        - Subscribes: `nav_path` (`nav_msgs/Path`)

        Returns:
        - None. Side-effect: updates internal path-following state.
        """
        self.poses = list(msg.poses)
        self.pose_index = 0
        if self.poses:
            self.get_global_posture()
            dists = [np.hypot(p.pose.position.x - self.posture[0],
                              p.pose.position.y - self.posture[1]) for p in self.poses]
            # argmin returns the first index on ties, so a co-located
            # rotation block at the robot's position is entered at its start.
            self.pose_index = int(np.argmin(dists))
        self.path_active = len(self.poses) > 0
        self.get_logger().info("New Path Received")

    def compute_ff_from_poses(self, p_i: PoseStamped, p_j: PoseStamped) -> Tuple[float, float]:
        """Compute feedforward twist from two successive stamped poses.

        Parameters:
        - p_i: Earlier `PoseStamped` in `map` frame.
        - p_j: Later `PoseStamped` in `map` frame.

        Behavior:
        - Computes `dt` from header stamps, distance `dx, dy`, and yaw change.
        - Returns `(v_ref, w_ref)` as linear and angular speeds.

        Returns:
        - Tuple `(v_ref, w_ref)` in SI units.
        """
        dt = max(1e-3, (Time.from_msg(p_j.header.stamp) - Time.from_msg(p_i.header.stamp)).nanoseconds / 1e9)
        dx = p_j.pose.position.x - p_i.pose.position.x
        dy = p_j.pose.position.y - p_i.pose.position.y
        yaw_i = self.quat_to_yaw(p_i.pose.orientation)
        yaw_j = self.quat_to_yaw(p_j.pose.orientation)
        dyaw = self.angle_difference(yaw_j, yaw_i)
        v_ref = np.hypot(dx, dy) / dt
        w_ref = dyaw / dt
        return v_ref, w_ref

    def reference_update(self, msg: Float32MultiArray) -> None:
        """Legacy reference update from a float array.

        Parameters:
        - msg: `std_msgs/Float32MultiArray` with data `[x, y, yaw, v_ref, w_ref]`.

        Behavior:
        - Copies positions/velocities into `reference_posture` and `reference_velocity`.
        - Sets flags `reference_received=True` and `publishing=True`.

        ROS topics:
        - Subscribes: `trajectory` (`std_msgs/Float32MultiArray`) — legacy (optional)

        Returns:
        - None.
        """
        data = msg.data
        self.reference_posture = data[:3]
        self.reference_velocity = data[3:]
        self.reference_received = True
        self.publishing = True

    def wheel_velocity(self, linear_velocity: float, angular_velocity: float, wheel_radius: float, walker_width: float) -> Tuple[float, float]:
        """Convert body twist to left/right wheel angular velocities.

        Parameters:
        - linear_velocity: Body forward speed (m/s).
        - angular_velocity: Body yaw rate (rad/s).
        - wheel_radius: Wheel radius (m).
        - walker_width: Track width (m).

        Returns:
        - Tuple `(w_right, w_left)` angular wheel speeds in rad/s.
        """
        v_r = linear_velocity + angular_velocity*walker_width/2
        v_l = linear_velocity - angular_velocity*walker_width/2
        w_r = v_r/wheel_radius
        w_l = v_l/wheel_radius
        return [w_r, w_l]
    
    def get_global_posture(self) -> None:
        """Update `self.posture` by TF lookup from `map` to `base_footprint`.

        Behavior:
        - Queries TF2 for the latest transform and stores `[x, y, yaw]` in
            `self.posture`.

        ROS usage:
        - No topics; relies on TF2 lookups.

        Returns:
        - None. Side-effect: updates `self.posture`.
        """
        try:
            # Use latest available transform
            transform = self.tf_buffer.lookup_transform("map", "base_footprint", Time(clock_type=self.get_clock().clock_type))
            self.posture = [transform.transform.translation.x,transform.transform.translation.y,self.quat_to_yaw(transform.transform.rotation)]
            self._last_posture_update_ns = self.get_clock().now().nanoseconds
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self._last_tf_warn_ns >= int(1e9):
                self.get_logger().warn("Frame not found.")
                self._last_tf_warn_ns = now_ns

    def posture_is_stale(self, now: Time) -> bool:
        """True when no TF posture update has arrived within `tf_timeout`."""
        if self._last_posture_update_ns is None:
            return True
        return (now.nanoseconds - self._last_posture_update_ns) > self._tf_timeout_ns

    def quat_to_yaw(self, quat) -> float:
        """Convert quaternion to yaw (radians) using standard formula.

        Parameters:
        - quat: Geometry quaternion with components `x, y, z, w`.

        Returns:
        - Yaw angle in radians in [-pi, pi].
        """
        siny_cosp = 2 * (quat.w * quat.z + quat.x * quat.y)
        cosy_cosp = 1 - 2 * (quat.y * quat.y + quat.z * quat.z)
        yaw = np.arctan2(siny_cosp, cosy_cosp)
        return yaw
    
    def walker_velocity(self, left_wheel_vel: float, right_wheel_vel: float, wheel_radius: float, walker_width: float) -> Tuple[float, float]:
        """Convert wheel angular velocities to body linear/angular speeds.

        Parameters:
        - left_wheel_vel: Left wheel angular velocity (rad/s).
        - right_wheel_vel: Right wheel angular velocity (rad/s).
        - wheel_radius: Wheel radius (m).
        - walker_width: Track width (m).

        Returns:
        - Tuple `(lin_vel, ang_vel)` in SI units.
        """
        v_l = left_wheel_vel*wheel_radius
        v_r = right_wheel_vel*wheel_radius
        lin_vel = (v_l+v_r)/2
        ang_vel = (v_r-v_l)/(walker_width)
        return [lin_vel,ang_vel]

    def CL_feedback(self, K1: float, K2: float, K3: float, v_ref: float = 0.0, w_ref: float = 0.0) -> Tuple[float, float]:
        """Feedback linearization with feedforward twist.

        Parameters:
        - K1, K2, K3: Controller gains for x, y, and yaw coupling.
        - v_ref: Feedforward linear speed (m/s).
        - w_ref: Feedforward angular speed (rad/s).

        Returns:
        - Tuple `(lin_velocity, ang_vel)` suitable for wheel conversion.
        """
        lin_velocity = v_ref * np.cos(self.error_posture[2]) + K1 * self.error_posture[0]
        if abs(v_ref) < 1e-3:
            # No feedforward speed, so the Kanayama lateral term is unavailable.
            # If the target is away, steer by bearing to it (heading-only
            # control cannot remove lateral error and leaves the robot parked
            # offset from the goal); once close, correct pure heading.
            if np.hypot(self.error_posture[0], self.error_posture[1]) > 0.1:
                heading_err = np.arctan2(self.error_posture[1], self.error_posture[0])
            else:
                heading_err = self.error_posture[2]
            ang_vel = w_ref + K3 * heading_err
        else:
            # Standard Kanayama form: both lateral and heading terms scale with v_ref
            ang_vel = w_ref + v_ref * (K2 * self.error_posture[1] + K3 * np.sin(self.error_posture[2]))
        return lin_velocity, ang_vel

    def find_pose_index_for_time(self, now: Time) -> int:
        """Index of the last pose whose timestamp is <= `now`.

        Parameters:
        - now: Current ROS time.

        Returns:
        - Index in `[0, len(poses)-1]` using binary search over pose stamps.
        """
        if not self.poses:
            return 0
        t = now.nanoseconds / 1e9
        stamps = [Time.from_msg(p.header.stamp).nanoseconds / 1e9 for p in self.poses]
        if t < stamps[0]:
            return 0
        if t >= stamps[-1]:
            return len(stamps) - 1
        # Binary search for rightmost value <= t
        lo, hi = 0, len(stamps) - 1
        while lo <= hi:
            mid = (lo + hi) // 2
            if stamps[mid] <= t:
                lo = mid + 1
            else:
                hi = mid - 1
        return max(0, hi)
    
    def _advance_pose_index(self) -> None:
        """Advance pose_index when the robot has passed the current waypoint.

        Two waypoint types need different advance criteria:

        Rotation waypoints (consecutive poses share the same x,y — the robot
        must spin in place): the trajectory generator emits these with
        identical coordinates, so a near-zero position step (< 1 mm) detects
        them without misclassifying closely spaced translation samples (e.g.
        corner-arc points a few cm apart).  Advance only when the robot is at
        the waypoint AND its heading is within ~14° of the target heading —
        heading alone would also skip waypoints that are still far away.

        Translation waypoints: advance when the robot is within 0.2 m of the
        waypoint, or when the robot has progressed beyond it ALONG THE PATH
        direction (overshoot).  The path direction — not the robot's heading —
        must decide "passed": while the robot is still turning at a corner,
        the new leg's waypoints are momentarily behind its heading, and a
        heading-relative test skips them all, leaving the reference far down
        the leg.  The feedback then pulls the robot backwards toward it and
        can stall in a creeping equilibrium instead of turning onto the leg.
        """
        while self.pose_index < len(self.poses) - 1:
            p_curr = self.poses[self.pose_index]
            p_next = self.poses[self.pose_index + 1]

            to_wp = np.array([p_curr.pose.position.x - self.posture[0],
                              p_curr.pose.position.y - self.posture[1]])
            dist = float(np.linalg.norm(to_wp))

            # Rotation waypoint: next pose is at the same (x, y)
            pos_step = float(np.hypot(
                p_next.pose.position.x - p_curr.pose.position.x,
                p_next.pose.position.y - p_curr.pose.position.y,
            ))
            if pos_step < 1e-3:
                wp_yaw = self.quat_to_yaw(p_curr.pose.orientation)
                if dist < 0.5 and abs(self.angle_difference(self.posture[2], wp_yaw)) < 0.25:
                    self.pose_index += 1
                else:
                    break
            else:
                # Translation waypoint: passed when the robot's projection
                # onto the local path direction lies beyond the waypoint
                path_dir = np.array([
                    p_next.pose.position.x - p_curr.pose.position.x,
                    p_next.pose.position.y - p_curr.pose.position.y,
                ]) / pos_step
                progressed = float(np.dot(-to_wp, path_dir)) > 0.0
                if dist < 0.2 or (dist < 0.5 and progressed):
                    self.pose_index += 1
                else:
                    break

    def run(self) -> None:
        """Main control loop: track path, compute errors, publish wheel speeds.

        Behavior:
        - If a path is active, advances pose_index spatially (not by time),
            computes local posture error, feedforward twist, applies feedback,
            converts to wheel velocities, and publishes.
        - Loops at `1/self.ts` until shutdown.

        ROS topics:
        - Publishes: `left_wheel_velocity`, `right_wheel_velocity`

        Returns:
        - None. Side-effect: publishes wheel commands continuously.
        """
        K1, K2, K3 = self.ctrl_gains
        v_max = self.v_max
        w_max = self.w_max
        now = self.get_clock().now()
        if self.path_active and self.pose_index < len(self.poses):
            # Get robot pose first so _advance_pose_index can use it
            self.get_global_posture()
            if self.posture_is_stale(now):
                # TF watchdog: without a recent map→base_footprint fix every
                # error term is computed from a stale posture — stop instead.
                if now.nanoseconds - self._last_tf_warn_ns >= int(1e9):
                    self.get_logger().warn("TF posture stale — stopping wheels.")
                    self._last_tf_warn_ns = now.nanoseconds
                self.left_wheel_pub.publish(Float64(data=0.0))
                self.right_wheel_pub.publish(Float64(data=0.0))
                return
            self._advance_pose_index()
            if self.pose_index >= len(self.poses) - 1:
                last_p = self.poses[-1]
                if np.hypot(self.posture[0] - last_p.pose.position.x,
                            self.posture[1] - last_p.pose.position.y) < self.goal_tolerance:
                    self.path_active = False
                    self.left_wheel_pub.publish(Float64(data=0.0))
                    self.right_wheel_pub.publish(Float64(data=0.0))
                    self.get_logger().info("Goal reached.")
                    return
            i = self.pose_index
            p_i = self.poses[i]
            p_j = self.poses[i+1] if (i + 1) < len(self.poses) else self.poses[i]

            self.reference_posture = [p_i.pose.position.x, p_i.pose.position.y, self.quat_to_yaw(p_i.pose.orientation)]
            self.reference_stamp = p_i.header.stamp
            self.local_posture_error(p_i)
            v_ref, w_ref = self.compute_ff_from_poses(p_i, p_j)
            lin_vel, ang_vel = self.CL_feedback(K1, K2, K3, v_ref=v_ref, w_ref=w_ref)
            lin_vel_limited = max(-v_max, min(lin_vel, v_max))
            ang_vel_limited = max(-w_max, min(ang_vel, w_max))
            w_r, w_l = self.wheel_velocity(lin_vel_limited, ang_vel_limited, self.wheel_radius, self.walker_width)
            if self.debug:
                self.get_logger().info(f"Pose {self.pose_index} Time: {p_i.header.stamp}")
                self.get_logger().info(f"Current Pose: {self.posture}")
                self.get_logger().info(f"Reference Pose: {self.reference_posture}")
                self.get_logger().info(f"Error: {self.error_posture}")
                self.get_logger().info(f"Reference Twist: {v_ref}, {w_ref}")
                self.get_logger().info(f"Control velocity: {lin_vel}, {ang_vel}")
                self.get_logger().info(f"Limited control velocity: {lin_vel_limited}, {ang_vel_limited}")
                self.get_logger().info(f"Wheel Velocities: Left Wheel: {w_l}, Right Wheel: {w_r}")
            self.left_wheel_pub.publish(Float64(data=w_l))
            self.right_wheel_pub.publish(Float64(data=w_r))
            if self.logging:
                self.log_data.stamp = now.to_msg()
                self.log_data.data.data = [self.posture[0], self.posture[1], self.posture[2],
                                           self.error_posture[0], self.error_posture[1], self.error_posture[2],
                                           lin_vel, ang_vel, lin_vel_limited, ang_vel_limited,
                                           self.reference_posture[0], self.reference_posture[1], self.reference_posture[2]]
                self.log_pub.publish(self.log_data)
        else:
            # no active path: hold still
            self.left_wheel_pub.publish(Float64(data=0.0))
            self.right_wheel_pub.publish(Float64(data=0.0))

def main(args=None) -> None:
    """Initialize ROS node and run the controller.

    Behavior:
    - Initializes rclpy and creates a `Controller` node.
    - Calls the `run` method to start the control loop.
    - Cleans up on shutdown.

    Returns:
    - None.
    """
    rclpy.init(args=args)
    controller = Controller()
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()



        

    
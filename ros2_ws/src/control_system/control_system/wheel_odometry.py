"""Wheel Odometry for a differential-drive walker.

This ROS node computes odometry and maintains TF frames using wheel encoder
data from `sensor_msgs/JointState`. It converts wheel angular
positions/velocities into robot body velocity `(v, w)`, integrates pose
`[x, y, theta]`, and publishes `nav_msgs/Odometry`. It also broadcasts TF
transforms for the following frames:

- map → odom (static or zero transform at startup)
- odom → base_footprint (dynamic, from integrated pose)
- base_footprint → laser (static sensor offset)

ROS topics:
- Subscribes: `/encoder_data` (`sensor_msgs/JointState`)
- Publishes: `/odom` (`nav_msgs/Odometry`)

Usage notes:
- Supports two integration modes: position-based (integrate angle deltas) and
    velocity-based (integrate body velocity from encoder velocities).
- Covariances are set to a simple diagonal with identical values for pose and
    twist; tune as needed.
"""

import rclpy
from rclpy.time import Time
from rclpy.node import Node
from rclpy.publisher import Publisher
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import tf2_ros
from typing import List, Optional

class WheelOdometry(Node):
    """Compute and publish odometry from wheel encoders, maintain TF tree.

    General behavior:
    - Subscribes to `/encoder_data` (`sensor_msgs/JointState`).
    - Converts wheel angular positions/velocities to body speed `(v, w)`.
    - Integrates pose `[x, y, theta]` over time.
    - Publishes `/odom` (`nav_msgs/Odometry`) with pose, twist, and covariance.
    - Broadcasts TF frames for `map→odom`, `odom→base_footprint`, and a static
      `base_footprint→laser` sensor transform.

    Attributes:
    - wheel_diameter: Wheel diameter in meters.
    - wheel_base: Track width (distance between wheels) in meters.
    - prev_wheel_ang_positions: Previous wheel angle positions `[left, right]` (rad).
    - wheel_velocity: Current wheel angular velocities `[left, right]` (rad/s).
    - body_velocity: Current body linear/angular velocities `[v, w]` (m/s, rad/s).
    - current_pose: Current pose `[x, y, theta]` (meters, meters, radians).
    - covariance: 6x6 flattened covariance used for pose and twist.
    - prev_stamp: Previous header stamp for inter-message dt calculation.
    - prev_wheel_velocities: Previous wheel angular velocities `[left, right]`.
    - wheel_sub: Subscriber to `/encoder_data`.
    - odom_pub: Publisher for `/odom`.
    - frame_broadcaster: TF broadcaster for dynamic frames.
    - static_frame_broadcaster: TF broadcaster for static frames.
    - position_mode: If True, integrates using angle positions; else velocities.
    - ts: Nominal sample period used by the main loop rate.
    """
    def __init__(self) -> None:
        """Initialize ROS node, state, subscribers, publishers, and TF frames.

        Behavior:
        - Initializes the node `wheel_odometry_node` and a `50 Hz` loop rate.
        - Creates subscribers/publishers for `/encoder_data` and `/odom`.
        - Sets default geometry parameters and covariance.
        - Adds static and initial TF frames:
            - `map→odom` (identity)
            - `odom→base_footprint` (updated dynamically in `publish_odometry()`)
            - `base_footprint→laser` (fixed x-offset for the LiDAR)
        """
        super().__init__('wheel_odometry_node')
        #Parameters
        self.declare_parameter('wheel_diameter',0.235)  # meters
        self.declare_parameter('wheel_base',0.660)       # meters
        self.declare_parameter('position_mode',False)  # True: integrate from positions; False: from velocities
        self.declare_parameter('ts',0.02)     # s
        self.declare_parameter('laser_offset_x',0.508) # meters
        self.declare_parameter('debug',False)
        self.declare_parameter('publish_map_odom',True)  # False when slam_toolbox provides map->odom
        self.wheel_diameter: float = self.get_parameter('wheel_diameter').value
        self.wheel_base: float = self.get_parameter('wheel_base').value
        self.debug = self.get_parameter('debug').value
        self.prev_wheel_ang_positions: List[float] = [0.0, 0.0]  # left, right
        self._positions_initialized: bool = False
        self.wheel_velocity: List[float] = [0.0,0.0] #left, right
        self.body_velocity: List[float] = [0.0,0.0] #lin,ang
        self.current_pose: List[float] = [0.0, 0.0, 0.0]  # x, y, theta
        self.covariance: List[float] = [0.0]*36  # 6x6 covariance
        self.prev_stamp: Optional[Time] = None
        self.prev_wheel_velocities: List[float] = [0, 0]
        self.covariance[0] = self.covariance[7] = self.covariance[14] = self.covariance[21] = self.covariance[28] = self.covariance[35] = 0.5
        self.wheel_sub = self.create_subscription(JointState, '/encoder_data', self.wheel_callback, 10)
        self.odom_pub: Publisher = self.create_publisher(Odometry, '/odom', 10)
        self.frame_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.static_frame_broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        self.position_mode = self.get_parameter('position_mode').value
        self.ts: float = self.get_parameter('ts').value
        if self.get_parameter('publish_map_odom').value: self.add_frame(frame_id="map",child_frame_id="odom")
        self.add_frame(frame_id="odom",child_frame_id="base_footprint")
        self.add_frame(frame_id="base_footprint",child_frame_id="laser",x=self.get_parameter("laser_offset_x").value,static=True)
        self.main_loop = self.create_timer(self.ts,self.loop)

    def add_frame(self, frame_id: str, child_frame_id: str, x: float = 0.0, y: float = 0.0, z: float = 0.0, w: float = 1.0, wx: float = 0.0, wy: float = 0.0, wz: float = 0.0, static: bool = False) -> None:
        """Broadcast a TF transform for the given frame pair.

        Parameters:
        - frame_id: Parent frame name.
        - child_frame_id: Child frame name.
        - x, y, z: Translation in meters.
        - w, wx, wy, wz: Quaternion components (w is scalar part).
        - static: If True, uses `StaticTransformBroadcaster`; otherwise dynamic.

        ROS usage:
        - No topics; uses TF broadcasters to update the TF tree.

        Returns:
        - None. Side-effect: sends the transform over TF.
        """
        if self.debug:
            self.get_logger().info(f"Broadcasting TF: {frame_id} -> {child_frame_id} | "
                                   f"Translation: ({x}, {y}, {z}) | Rotation: ({w}, {wx}, {wy}, {wz})")
        frame = TransformStamped()
        frame.header.stamp = self.get_clock().now().to_msg()
        frame.header.frame_id = frame_id
        frame.child_frame_id = child_frame_id
        frame.transform.translation.x = x
        frame.transform.translation.y = y
        frame.transform.translation.z = z
        frame.transform.rotation.w = w
        frame.transform.rotation.x = wx
        frame.transform.rotation.y = wy
        frame.transform.rotation.z = wz
        if static:
            self.static_frame_broadcaster.sendTransform(frame)
        else:
            self.frame_broadcaster.sendTransform(frame)

    def update_from_wheel_positions(self, left_pos: float, right_pos: float) -> None:
        """Integrate pose from absolute wheel angles (position mode).

        Parameters:
        - left_pos: Left wheel absolute angle in radians.
        - right_pos: Right wheel absolute angle in radians.

        Behavior:
        - Differences against the previous absolute angles to obtain deltas
          (the encoders report cumulative angles, not per-message deltas).
        - Converts angle deltas to arc lengths using `wheel_diameter`.
        - Uses the same right-handed differential-drive kinematics as the
          velocity mode (y grows with `+sin(theta)`; exact-arc branch uses
          sin for x and cos for y).
        - Calls `publish_odometry()` to publish `/odom` and TF.

        ROS usage:
        - No topics directly; invoked from the `/encoder_data` subscriber when
            `position_mode=True`.

        Returns:
        - None. Side-effect: updates internal pose and publishes odometry/TF.
        """
        left_delta = left_pos - self.prev_wheel_ang_positions[0]
        right_delta = right_pos - self.prev_wheel_ang_positions[1]
        self.prev_wheel_ang_positions = [left_pos, right_pos]

        left_dist = (left_delta * self.wheel_diameter) / 2.0
        right_dist = (right_delta * self.wheel_diameter) / 2.0

        dist = (left_dist + right_dist) / 2.0
        theta_change = (right_dist - left_dist) / self.wheel_base
        theta = self.current_pose[2]

        if abs(theta_change) < 1e-6:
            self.current_pose[0] += dist * np.cos(theta + theta_change / 2.0)
            self.current_pose[1] += dist * np.sin(theta + theta_change / 2.0)
            self.current_pose[2] += theta_change
        else:
            # Exact arc (ICC) integration — same frame as velocity mode
            R = dist / theta_change
            self.current_pose[0] += R * (np.sin(theta + theta_change) - np.sin(theta))
            self.current_pose[1] += R * (-np.cos(theta + theta_change) + np.cos(theta))
            self.current_pose[2] += theta_change
        self.publish_odometry()
    
    def update_from_wheel_velocity(self, msg: JointState) -> None:
        """Integrate pose and compute body velocity from encoder velocities.

        Parameters:
        - msg: `sensor_msgs/JointState` with position, velocity, and header stamp.

        Behavior:
        - Computes dt from header stamp difference.
        - Averages current and previous wheel velocities for smoothing.
        - Converts to body velocity `(v, w)` and integrates pose over dt.
        - Updates `body_velocity`, `current_pose`, and calls `publish_odometry()`.
        - Stores previous stamp and velocities for the next iteration.

        ROS usage:
        - Triggered by the `/encoder_data` subscriber callback.

        Returns:
        - None. Side-effect: updates pose/velocity and publishes odometry/TF.
        """
        dt = (Time.from_msg(msg.header.stamp) - Time.from_msg(self.prev_stamp)).nanoseconds / 1e9
        left_wheel_velocity  = (self.wheel_velocity[0] + self.prev_wheel_velocities[0]) / 2
        right_wheel_velocity = (self.wheel_velocity[1] + self.prev_wheel_velocities[1]) / 2
        v_l = left_wheel_velocity  * self.wheel_diameter / 2
        v_r = right_wheel_velocity * self.wheel_diameter / 2
        self.get_logger().debug(f"v_l={v_l:.4f} v_r={v_r:.4f}")
        lin_vel = (v_l + v_r) / 2
        ang_vel = (v_r - v_l) / self.wheel_base
        self.body_velocity = [lin_vel, ang_vel]
        theta = self.current_pose[2]
        if abs(ang_vel) > 1e-6:
            # Exact arc (ICC) integration — no discretisation error on curved arcs
            R = lin_vel / ang_vel
            dtheta = ang_vel * dt
            self.current_pose[0] += R * (np.sin(theta + dtheta) - np.sin(theta))
            self.current_pose[1] += R * (-np.cos(theta + dtheta) + np.cos(theta))
            self.current_pose[2] += dtheta
        else:
            self.current_pose[0] += lin_vel * np.cos(theta) * dt
            self.current_pose[1] += lin_vel * np.sin(theta) * dt
        self.publish_odometry()
        self.prev_stamp = msg.header.stamp
        self.prev_wheel_velocities = [msg.velocity[0], msg.velocity[1]]

    def publish_odometry(self) -> None:
        """Publish `/odom` and broadcast the `odom→base_footprint` TF.

        Behavior:
        - Fills `nav_msgs/Odometry` with pose from `current_pose` and twist
            from `body_velocity`.
        - Uses `self.covariance` for both pose and twist covariances.
        - Publishes on `/odom` and updates TF via `add_frame()`.

        ROS topics:
        - Publishes: `/odom` (`nav_msgs/Odometry`)

        Returns:
        - None. Side-effect: message publication and TF update.
        """
        odom_msg = Odometry()
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = "odom"
        odom_msg.child_frame_id = "base_footprint"

        odom_msg.pose.pose.position.x = self.current_pose[0]
        odom_msg.pose.pose.position.y = self.current_pose[1]
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.covariance = self.covariance

        qz = np.sin(self.current_pose[2] / 2.0)
        qw = np.cos(self.current_pose[2] / 2.0)
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw

        odom_msg.twist.twist.linear.x = self.body_velocity[0]
        odom_msg.twist.twist.angular.z = self.body_velocity[1]
        odom_msg.twist.covariance = self.covariance
        self.add_frame(frame_id="odom", child_frame_id="base_footprint", x=self.current_pose[0], y=self.current_pose[1], w=qw, wz=qz)
        self.odom_pub.publish(odom_msg)

    def wheel_callback(self, msg: JointState) -> None:
        """Subscriber callback for `/encoder_data` to update odometry state.

        Parameters:
        - msg: `sensor_msgs/JointState` with position[0/1], velocity[0/1],
            and header stamp for left/right wheels respectively.

        Behavior:
        - If `position_mode` is True, integrates using angle positions via
            `update_from_wheel_positions()`.
        - Otherwise, on the first message, initializes previous stamp and
            velocities; on subsequent messages, updates via
            `update_from_wheel_velocity()`.

        ROS topics:
        - Subscribes: `/encoder_data` (`sensor_msgs/JointState`)

        Returns:
        - None. Side-effect: updates internal state and publishes odometry/TF.
        """
        if self.position_mode:
            if not self._positions_initialized:
                # First message: latch absolute angles so the first delta
                # doesn't integrate the encoders' entire boot-time count.
                self.prev_wheel_ang_positions = [msg.position[0], msg.position[1]]
                self._positions_initialized = True
                return
            self.update_from_wheel_positions(msg.position[0], msg.position[1])
        else:
            if self.prev_stamp is None:
                self.prev_stamp = msg.header.stamp
                self.prev_wheel_velocities[0] = msg.velocity[0]
                self.prev_wheel_velocities[1] = msg.velocity[1]
                return
            self.wheel_velocity[0] = msg.velocity[0]
            self.wheel_velocity[1] = msg.velocity[1]
            self.update_from_wheel_velocity(msg)
    def loop(self) -> None:
        """Main callback to keep the node running.

        Behavior:
        - Continuously sleeps at the defined rate until shutdown.

        Returns:
        - None. Side-effect: maintains node activity.
        """
        if self.get_parameter('publish_map_odom').value: self.add_frame(frame_id="map",child_frame_id="odom")
        #self.add_frame(frame_id="odom",child_frame_id="base_footprint")
    
def main(args=None):
    """Main loop to keep the node running. 
    If you are running simulations, uncomment the add_frame lines to generate static frames between map, odom, and base_footprint.
    """
    rclpy.init(args=args)
    wheel_odometry = WheelOdometry()
    try:
        rclpy.spin(wheel_odometry)
    except KeyboardInterrupt:
        pass
    finally:
        wheel_odometry.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
            
if __name__ == '__main__':
    main()
        
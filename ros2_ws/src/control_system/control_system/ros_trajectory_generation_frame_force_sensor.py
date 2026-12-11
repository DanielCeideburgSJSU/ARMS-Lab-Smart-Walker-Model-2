#!/usr/bin/env python3
"""
Trajectory generation with force sensor context and Path publishing.

This module defines `Path`, which maintains trajectory state (x, y, theta,
velocities, timestamps), subscribes to input twist and path messages, and
publishes `nav_msgs/Path` for visualization and controller consumption.
Type hints and docstrings are added for clarity.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.time import Time, Duration
from typing import List, Tuple, Optional
from std_msgs.msg import Float64, Float32MultiArray
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path as RosPath
import matplotlib.pyplot as plt
import tf2_ros

class Trajectory_Generator(Node):
    """Maintain and publish local trajectory and path representations.

    Attributes:
    - x, y, theta: trajectory arrays.
    - v, w: linear and angular velocity arrays.
    - v_max, a_max: maximum velocity and acceleration parameters.
    - t: per-sample time deltas.
    - ts: default time step.
    - new: flag indicating a new trajectory is available.
    - current_posture: [x, y, yaw] from TF.
    - input_twist: [v, w] user input (filtered).
    - path: 2xN ndarray path to follow.
    - nav_path_pub: publisher for `nav_msgs/Path`.
    - tf_buffer, tf_listener: TF2 utilities.
    """
    def __init__(self):
        super().__init__("trajectory_generator_node")
        self.declare_parameter('v_max',0.6)  # m/s
        self.declare_parameter('a_max',5)    # m/s^2
        self.declare_parameter('ts',0.01)     # s
        self.x = []
        self.y = []
        self.theta = []
        self.v = []
        self.w = []
        self.v_max = self.get_parameter('v_max').value
        self.a_max = self.get_parameter('a_max').value
        self.t = []
        self.ts = self.get_parameter('ts').value
        self.new = False
        self.current_posture: List[float] = [0,0,0]
        self.input_twist: List[float] = [0,0]
        self.path: Optional[np.ndarray] = np.array([],dtype=np.float64)
        # Lazy-initialized publisher for nav_msgs/Path_
        self.nav_path_pub: Publisher = self.create_publisher(RosPath, "nav_path", 1)
        self.input_twist_sub = self.create_subscription(Twist, '/input_twist', self.receive_input_twist, 10)
        self.path_sub = self.create_subscription(Float32MultiArray,'path',self.receive_path,10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer,node=self)

    def receive_input_twist(self, msg: Twist) -> None:
        """Update filtered user input twist.

        Args:
        - msg: geometry_msgs/Twist with `linear.x` (m/s) and `angular.z` (rad/s).

        Behavior:
        - Applies a simple exponential smoothing with factor `alpha=0.3` to
            `self.input_twist` to reduce abrupt changes.
        - Rounds values to one decimal place to match downstream usage.
        """
        # Filtered input
        alpha = 0.3
        reference_twist = [msg.linear.x, msg.angular.z]
        self.input_twist = [round((1 - alpha) * self.input_twist[0] + alpha * reference_twist[0],1), round((1 - alpha) * self.input_twist[1] + alpha * reference_twist[1],1)]

    def update_posture(self) -> None:
        """Refresh `current_posture` by querying TF.

        Behavior:
        - Looks up the latest transform from `map` to `base_footprint`.
        - Stores `[x, y, yaw]` in `self.current_posture`.
        - Logs a message if the transform is unavailable.
        """
        try:
            # Use latest available transform
            transform = self.tf_buffer.lookup_transform("map", "base_footprint", Time(clock_type=self.get_clock().clock_type))
            self.current_posture = [transform.transform.translation.x,transform.transform.translation.y,self.quat_to_yaw(transform.transform.rotation)]
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            print("Frame not found.")

    def quat_to_yaw(self, quat) -> float:
        """Convert a quaternion to yaw angle.

        Args:
        - quat: geometry_msgs/Quaternion-like object with fields x,y,z,w.

        Returns:
        - Yaw in radians in the range [-pi, pi].
        """
        siny_cosp = 2 * (quat.w * quat.z + quat.x * quat.y)
        cosy_cosp = 1 - 2 * (quat.y * quat.y + quat.z * quat.z)
        yaw = np.arctan2(siny_cosp, cosy_cosp)
        return yaw
    
    def receive_path(self, msg: Float32MultiArray) -> None:
        """Handle an incoming path message and store it as a 2xN array.

        Args:
        - msg: std_msgs/Float32MultiArray where `dim[0].size` indicates row
            count (typically 2 for x,y), and `data` contains concatenated values.

        Behavior:
        - If `layout.data_offset == 1`, clears the path (`self.path = None`).
        - Otherwise reshapes `data` into `[height, len(data)//height]` and
            stores in `self.path` for trajectory generation.
        """
        if msg.layout.data_offset == 1:
            self.path = None
        else:
            data = msg.data
            height = msg.layout.dim[0].size
            flat_length = len(data)
            self.path = np.reshape(data,[height,flat_length//height])
            # First compute the full trajectory (which sets self.x, self.y, self.t)
        # Then publish a nav_msgs/Path with PoseStamped in the map frame with per-point stamps
    
    
    def yaw_to_quat(self, yaw: float):
        """Construct a quaternion representing a yaw rotation.

        Args:
        - yaw: heading angle in radians.

        Returns:
        - Lightweight object with fields x,y,z,w matching geometry_msgs/Quaternion.
        """
        half = yaw * 0.5
        cz = np.cos(half)
        sz = np.sin(half)
        # roll=pitch=0 => q = [0,0,sin(yaw/2),cos(yaw/2)]
        class Q:
            __slots__ = ("x","y","z","w")
        q = Q()
        q.x = 0.0
        q.y = 0.0
        q.z = float(sz)
        q.w = float(cz)
        return q

    def publish_nav_path(self, path_np: np.ndarray, frame_id: str = "map") -> None:
        """Publish a Path message from a 2xN array.

        Args:
        - path_np: numpy array of shape (2, N) with rows `[x; y]` in meters.
        - frame_id: TF frame for the header and poses (default: `map`).

        Behavior:
        - Computes per-point heading from successive segments.
        - Creates `PoseStamped` list and publishes `nav_msgs/Path` on `nav_path`.
        """
        if path_np is None or not isinstance(path_np, np.ndarray) or path_np.shape[0] < 2:
            return
        x = path_np[0, :]
        y = path_np[1, :]
        n = x.size
        if n == 0:
            return
        # Compute per-point yaw from path direction
        if n >= 2:
            dx = np.diff(x)
            dy = np.diff(y)
            seg_yaw = np.arctan2(dy, dx)
            theta = np.empty(n, dtype=float)
            theta[:-1] = seg_yaw
            theta[-1] = seg_yaw[-1]
        else:
            theta = np.array([0.0])

        ros_path = RosPath()
        now = self.get_clock().now()
        ros_path.header.stamp = now.to_msg()
        ros_path.header.frame_id = frame_id
        poses = []
        for i in range(n):
            ps = PoseStamped()
            ps.header.stamp = now.to_msg()
            ps.header.frame_id = frame_id
            ps.pose.position.x = float(x[i])
            ps.pose.position.y = float(y[i])
            ps.pose.position.z = 0.0
            q = self.yaw_to_quat(float(theta[i]))
            ps.pose.orientation.x = q.x
            ps.pose.orientation.y = q.y
            ps.pose.orientation.z = q.z
            ps.pose.orientation.w = q.w
            poses.append(ps)
        ros_path.poses = poses
        self.nav_path_pub.publish(ros_path)

    def publish_nav_path_from_state(self, frame_id: str = "map") -> None:
        """Publish Path from the internal trajectory state with time stamps.

        Args:
        - frame_id: TF frame for the header and poses.

        Behavior:
        - Converts `self.x`, `self.y`, `self.theta`, and `self.t` to lists.
        - Stamps each pose header at `start + cumulative(t[:i])` for playback.
        """
        #print(self.x,self.y,self.t)
        if self.x is None or self.y is None or self.t is None:
            return
        x = self.x.tolist() if isinstance(self.x, np.ndarray) else list(self.x)
        y = self.y.tolist() if isinstance(self.y, np.ndarray) else list(self.y)
        t = self.t.tolist() if isinstance(self.t, np.ndarray) else list(self.t)
        n = min(len(x), len(y), len(t))
        if n == 0:
            return
        ros_path = RosPath()
        start = self.get_clock().now()
        ros_path.header.stamp = start.to_msg()
        ros_path.header.frame_id = frame_id
        poses = []
        cum = 0.0
        for i in range(n):
            cum += float(t[i])
            ps = PoseStamped()
            ps.header.stamp = (start + Duration(seconds=cum)).to_msg()
            ps.header.frame_id = frame_id
            ps.pose.position.x = float(x[i])
            ps.pose.position.y = float(y[i])
            ps.pose.position.z = 0.0
            q = self.yaw_to_quat(float(self.theta[i]))
            ps.pose.orientation.x = q.x
            ps.pose.orientation.y = q.y
            ps.pose.orientation.z = q.z
            ps.pose.orientation.w = q.w
            poses.append(ps)
        ros_path.poses = poses
        self.nav_path_pub.publish(ros_path)
        return

    def local_trajectory_generation(self, path: Optional[np.ndarray], v_input: float = 0, time_step: float = 0.005, rotate_in_place: bool = True, w_rot_max: float = 0.3, angle_threshold: float = 0.5, window: int = 50) -> None:
        """Generate a time-parameterized local trajectory from a path.

        Args:
        - path: 2xN array of `[x; y]` in meters; if `None`, creates a single
            point at the current posture.
        - v_input: target forward speed (m/s), used to time segments.
        - time_step: nominal sample period (s) for rotation and segment timing.
        - rotate_in_place: whether to add an initial rotation sequence to align
            heading toward the first segment.
        - w_rot_max: maximum angular speed (rad/s) during in-place rotation.
        - angle_threshold: minimal required heading error (rad) to rotate.
        - window: number of path points to consider ahead from the closest point.

        Behavior:
        - Finds the closest path point to the current posture, then slices a
            window ahead to reduce computation and focus locally.
        - Optionally prepends an in-place rotation sequence to align yaw.
        - Computes per-point heading, linear speed (bounded by `v_input`), and
            angular speed from heading changes; sets time deltas per step.
        - Populates trajectory arrays (`self.x`, `self.y`, `self.theta`, `self.v`,
            `self.w`, `self.t`) and marks `self.new=True`.
        """
        self.update_posture()
        if path is None:
            self.x = [self.current_posture[0]]
            self.y = [self.current_posture[1]]
            self.theta = [self.current_posture[2]]
            self.t = [0]
            return
        
        print("V input: ", v_input)
        v_input = abs(v_input)
        v_input = round(v_input,1)
        if not isinstance(path, np.ndarray):
            print("Path is not a ndarray")
            return
        distances = np.linalg.norm(path.transpose() - self.current_posture[0:2], axis=1)
        print("Path Size:", path.shape)
        min_distance_index = np.argmin(distances)
        closest_point = path[:,min_distance_index]
        print("Closest point: ", closest_point)
        print("Closes point index:", min_distance_index)
        max_index = min(min_distance_index + window,path.shape[1])
        path = path[:,min_distance_index:max_index]
        print("New Path Size:", path.size)
        print("window: ", min_distance_index,max_index)
        y = path[1, :]
        x = path[0, :]
        if x.size < 2:
            print("Size of array too small.")
            return

        # Segment geometry
        dx = x[1:] - x[:-1]
        dy = y[1:] - y[:-1]
        seg_len = np.hypot(dx, dy)
        seg_theta = np.arctan2(dy, dx)  # length = N-1
        if v_input == 0:
            self.x = [x[0]]
            self.y = [y[0]]
            self.theta = [seg_theta[0]]
            self.t = [0]
            return

        # Current heading (fallback to first segment heading)
        try:
            init_heading = float(self.current_posture[2])
        except Exception:
            init_heading = float(seg_theta[0])

        # Helper: wrap angle to [-pi, pi]
        def wrap_pi(a: float) -> float:
            return (a + np.pi) % (2 * np.pi) - np.pi

        # Initial heading error relative to first segment
        alpha0 = wrap_pi(seg_theta[0] - init_heading)

        # Build initial in-place rotation sequence (multiple samples)
        rot_x, rot_y, rot_theta, rot_v, rot_w, rot_t = [], [], [], [], [], []
        if rotate_in_place and abs(alpha0) > angle_threshold:
            # Limit angular velocity, compute number of steps
            rot_time = abs(alpha0) / max(w_rot_max, 1e-6)
            k = max(1, int(np.ceil(rot_time / time_step)))

            # Headings from init -> target, include endpoint
            theta_seq = np.linspace(init_heading, init_heading + alpha0, k, endpoint=True)

            rot_x = [x[0]] * k
            rot_y = [y[0]] * k
            rot_theta = theta_seq.tolist()
            rot_v = [0.0] * k
            # Constant w across rotation steps
            rot_w = [float(alpha0 / (k * time_step))] * k
            rot_t = [float(time_step)] * k

        # Per-point headings for the path (match x/y length)
        N = x.size
        theta_pts = np.empty(N, dtype=float)
        theta_pts[:-1] = seg_theta
        theta_pts[-1] = seg_theta[-1]

        # Per-point linear speeds (capped by v_max)
        v_pts = np.zeros(N, dtype=float)
        if N > 1:
            v_pts[:-1] = np.minimum(seg_len / max(time_step, 1e-6), v_input)
            v_pts[-1] = 0.0

        # Per-point angular speeds from consecutive headings (wrapped)
        w_pts = np.zeros(N, dtype=float)
        prev_theta = rot_theta[-1] if len(rot_theta) > 0 else init_heading
        w_pts[0] = wrap_pi(theta_pts[0] - prev_theta) / max(time_step, 1e-6)
        if N > 1:
            dth = theta_pts[1:] - theta_pts[:-1]
            dth = (dth + np.pi) % (2 * np.pi) - np.pi
            w_pts[1:] = dth / max(time_step, 1e-6)

        t_pts = [time_step] * N
        for i in range(N-1):
                t_pts[i] = seg_len[i]/v_input


        # Concatenate rotation samples + path samples
        self.x = np.array(rot_x + x.tolist(), dtype=float)
        self.y = np.array(rot_y + y.tolist(), dtype=float)
        self.theta = np.array(rot_theta + theta_pts.tolist(), dtype=float)
        self.v = np.round(np.array(rot_v + v_pts.tolist(), dtype=float), 2)
        self.w = np.round(np.array(rot_w + w_pts.tolist(), dtype=float), 2)
        self.t = np.array(rot_t + t_pts, dtype=float)
        self.new = True

    def to_list(self) -> Tuple[List[float], List[float], List[float], List[float], List[float], List[float]]:
        """Return trajectory arrays as Python lists and reset `new` flag.

        Returns:
        - Tuple of lists `(x, y, theta, v, w, t)`.
        """
        self.new = False
        x,y,theta,v,w,t = self.x,self.y,self.theta,self.v,self.w, self.t
        if type(self.x) is not list:
            x = self.x.tolist()
        if type(self.y) is not list:
            y = self.y.tolist()
        if type(self.theta) is not list:
            theta = self.theta.tolist()
        if type(self.v) is not list:
            v= self.v.tolist()
        if type(self.w) is not list:
            w = self.w.tolist()
        if type(self.t) is not list:
            t = self.t.tolist()
        return x,y,theta,v,w,t
    
    def receive_posture(self, msg: Float32MultiArray) -> None:
        """Update `current_posture` from a message.

        Expects `msg.data` structured as `[x, y, yaw]` in SI units.
        """
        self.current_posture = msg.data

    def angle_difference(self, angle1: float, angle2: float) -> float:
        """Smallest signed angular difference.

        Args:
        - angle1: first angle (rad).
        - angle2: second angle (rad).

        Returns:
        - Value in (-pi, pi] representing `angle1 - angle2` modulo 2*pi.
        """
        diff = (angle1-angle2)%(2*np.pi)
        if diff > np.pi:
            diff -= 2*np.pi
        return diff


def main(args=None) -> None:
    """ROS entry point: initialize node, wire up topics, and spin.

    Behavior:
    - Initializes `Trajectory_Generator` node.
    - Subscribes to `path` for input paths and `/input_twist` for user commands
        via the `Path` instance.
    - Generates local trajectories continuously using `local_trajectory_generation`
        based on the latest path and input twist.
    - Publishes timed `nav_path` (`nav_msgs/Path`) from the internal state.
    - Optionally plots the path for debugging when enabled.

    ROS topics:
    - Subscribes: `path` (`std_msgs/Float32MultiArray`)
    - Subscribes: `/input_twist` (`geometry_msgs/Twist`) — handled by `Path.receive_input_twist`
    - Publishes: `nav_path` (`nav_msgs/Path`)

    Returns:
    - None.
    """
    rclpy.init(args=args)
    gen = Trajectory_Generator()
    limit = False
    t_s = 0.01
    '''
    t = np.linspace(0,10,int(10/t_s))
    p = 0.5 * np.stack([np.cos(0.1*2*np.pi*t)-1,np.sin(0.1*2*np.pi*t)]) #Circle
    p = np.stack([np.linspace(0,0,len(t)),np.linspace(2,0,len(t))])
    p = np.array([-1*p[1,:],p[0,:]],dtype=np.float16)
    gen.new = True
    gen.publish_nav_path_from_state()
    '''
    try:
        rclpy.spin(gen)
    except KeyboardInterrupt:
        pass
    finally:
        gen.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
if __name__ == "__main__":
    main()

    




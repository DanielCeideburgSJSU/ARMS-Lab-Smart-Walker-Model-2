#!/usr/bin/env python3
"""Trajectory generation and timed path publisher (map frame).

This module computes local trajectories from 2xN path arrays and publishes a
timed `nav_msgs/Path` for downstream controllers. It can generate a trajectory
that includes optional in-place rotations to align with the path start/end
headings, and it stamps each `PoseStamped` based on per-sample durations.

ROS topics:
- Subscribes: `path` (`std_msgs/Float32MultiArray`) — path input (2xN or 3xN)
- Subscribes: `/walker_posture` (`std_msgs/Float32MultiArray`) — optional current posture
- Publishes: `nav_path` (`nav_msgs/Path`) — timed path in `map` frame

Notes:
- Uses TF2 to fetch current posture from `map→base_footprint` when available.
- If the incoming path is 3xN, the last row is treated as desired final heading.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Duration, Time
from std_msgs.msg import Float64, Float32MultiArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
import tf2_ros

class TrajectoryGenerator(Node):
    """Maintain trajectory state and publish timed `nav_msgs/Path`.

    General behavior:
    - Receives path arrays via `path` topic and generates trajectories.
    - Converts `self.x, self.y, self.theta, self.t` into a `nav_msgs/Path` with
        stamped `PoseStamped` in the `map` frame.
    - Queries TF2 for current posture to align headings and choose a local slice
        of the path near the robot.

    Attributes:
    - x, y, theta: Trajectory arrays (positions and heading) per sample.
    - v, w: Linear and angular speeds per sample.
    - v_max, a_max: Maximum linear speed and acceleration parameters.
    - t: Per-sample time deltas.
    - ts: Default time step for generation.
    - new: Flag indicating a new trajectory is available.
    - current_posture: `[x, y, yaw]` from TF or external input.
    - nav_path_pub: Publisher for `nav_path`.
    - tf_buffer, tf_listener: TF utilities for posture lookup.
    """
    def __init__(self):
        super().__init__("trajectory_generator_node")
        #Parameters
        self.declare_parameter('v_max', 0.6)         # m/s
        self.declare_parameter('a_max', 5.0)         # m/s^2 — lower (e.g. 0.5) for smooth ramp
        self.declare_parameter('ts', 0.01)           # s
        self.declare_parameter('corner_blend_m', 0.5) # Bezier blend radius at corners (m)
        self.x = []
        self.y = []
        self.theta = []
        self.v = []
        self.w = []
        self.v_max = self.get_parameter('v_max').value
        self.a_max = self.get_parameter('a_max').value
        self.corner_blend_m = self.get_parameter('corner_blend_m').value
        self.t = []
        self.ts = self.get_parameter('ts').value
        self.new = False
        self.current_posture = [0, 0, 0]
        self._last_tf_warn_ns = 0
        # Lazy-initialized publisher for nav_msgs/Path
        self.nav_path_pub = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer,node=self)
        self.nav_path_pub = self.create_publisher(RosPath,"nav_path",10)
        self.ang_vel_pub = self.create_publisher(Float64, "angular_velocity", 10)
        self.lin_vel_pub = self.create_publisher(Float64, "linear_velocity", 10)
        self.trajectory_pub = self.create_publisher(Float32MultiArray, "trajectory", 10)
        self.path_sub = self.create_subscription(Float32MultiArray, "path", self.receive_path, 10)
        self.walker_sub = self.create_subscription(Float32MultiArray, "/walker_posture", self.receive_posture, 10)

    def receive_path(self, msg: Float32MultiArray):
        """Subscriber callback: receive a path and generate trajectory.

        Parameters:
        - msg: `std_msgs/Float32MultiArray` with `layout.dim[0].size` rows.
            If 2xN, rows are `[x; y]`. If 3xN, third row is final heading.

        Behavior:
        - When `data_offset == 1`, generates a trivial single-point trajectory
            at current posture.
        - Otherwise, reshapes the data into a path, optionally extracts final
            heading, and calls `trajectory_generation()`.
        - Publishes `nav_path` on every call — the controller uses spatial
          progress tracking so timestamp resets are harmless.

        ROS topics:
        - Subscribes: `path` (`std_msgs/Float32MultiArray`)
        - Publishes: `nav_path` (`nav_msgs/Path`)
        """
        if msg.layout.data_offset == 1:
            self.trajectory_generation(None, self.v_max, self.a_max, self.ts)
        else:
            data = msg.data
            height = msg.layout.dim[0].size
            flat_length = len(data)
            path = np.reshape(data, [height, flat_length // height])
            final_heading = None
            if height == 3:
                final_heading = float(path[2, -1])
                path = path[0:2, :]
            self.trajectory_generation(path, self.v_max, self.a_max, self.ts, final_heading=final_heading)
        try:
            self.publish_nav_path_from_state()
        except Exception as e:
            self.get_logger().error(f"Error publishing nav_path: {e}")
    
    def update_posture(self):
        """Update `current_posture` from TF (`map→base_footprint`).

        Behavior:
        - On success, sets `self.current_posture = [x, y, yaw]`.
        - Logs a warning if the transform is unavailable.

        ROS usage:
        - No topics; uses TF2 lookups.

        Returns:
        - None. Side-effect: updates `self.current_posture`.
        """
        try:
            # Use latest available transform
            transform = self.tf_buffer.lookup_transform("map", "base_footprint", Time(clock_type=self.get_clock().clock_type))
            self.current_posture = [transform.transform.translation.x,transform.transform.translation.y,self.quat_to_yaw(transform.transform.rotation)]
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self._last_tf_warn_ns >= int(2e9):
                self.get_logger().warn("map→base_footprint not found; using last known posture.")
                self._last_tf_warn_ns = now_ns

    def quat_to_yaw(self,quat):
        """Convert quaternion to yaw (radians).

        Parameters:
        - quat: Geometry quaternion with fields `x, y, z, w`.

        Returns:
        - Yaw angle in radians in `[-pi, pi]`.
        """
        siny_cosp = 2 * (quat.w * quat.z + quat.x * quat.y)
        cosy_cosp = 1 - 2 * (quat.y * quat.y + quat.z * quat.z)
        yaw = np.arctan2(siny_cosp, cosy_cosp)
        return yaw

    def yaw_to_quat(self, yaw: float):
        """Return geometry_msgs/Quaternion components (x,y,z,w) from yaw angle."""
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

    def publish_nav_path(self, path_np: np.ndarray, frame_id: str = "map"):
        """Publish `nav_msgs/Path` from a 2xN array of `[x; y]`.

        Parameters:
        - path_np: Numpy array with shape `(2, N)`.
        - frame_id: Target TF frame for the poses (default: `map`).

        Behavior:
        - Computes per-point yaw from successive path segments.
        - Creates `PoseStamped` list with immediate stamps and publishes.

        ROS topics:
        - Publishes: `nav_path` (`nav_msgs/Path`)

        Returns:
        - None.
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

    def publish_nav_path_from_state(self, frame_id: str = "map"):
        """Publish `nav_msgs/Path` from internal state with cumulative stamps.

        Behavior:
        - Converts `self.x`, `self.y`, `self.theta`, and `self.t` to lists.
        - Stamps pose `i` at `start + cumulative(t[:i])`: `t[i]` is the
          duration of the segment LEAVING pose `i`, so it must be added after
          stamping.  (Adding before stamping shifted every stamp by one
          segment, so downstream `v_ref = dist(i, i+1) / dt` used the wrong
          segment's duration.)

        ROS topics:
        - Publishes: `nav_path` (`nav_msgs/Path`)

        Returns:
        - None.
        """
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
            ps = PoseStamped()
            ps.header.stamp = (start + Duration(seconds=cum)).to_msg()
            cum += float(t[i])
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

    def _smooth_path_corners(
        self,
        x: np.ndarray,
        y: np.ndarray,
        blend_m: float = 0.5,
        angle_thresh: float = 0.35,
        n_arc: int = 10,
    ) -> tuple:
        """Replace sharp corners with quadratic Bezier arcs before densification.

        For each interior waypoint whose heading change exceeds *angle_thresh*
        (~20°), the sharp vertex is replaced by an arc that starts *blend_m*
        metres before the corner on the incoming segment and ends *blend_m*
        metres after the corner on the outgoing segment.  The original corner
        is kept only as the Bezier control point (not on the final path), so
        the robot rounds the corner rather than cutting through it.

        Safety guarantee: the arc lies within the convex hull of (p0, corner,
        p2).  For typical corridor turns this hull bows away from the inside
        obstacle.  With inflation_radius = 0.6 m and blend_m = 0.5 m the
        maximum arc deviation from the corner is 0.35 × 0.5 ≈ 0.18 m — well
        within the 0.6 m clearance.

        Adjacent-corner safety: blend is clamped to 45 % of each adjacent
        segment so two consecutive corners together consume ≤ 90 % of their
        shared segment, leaving a ≥ 10 % gap between arcs.
        """
        if len(x) < 3:
            return x, y

        def _wrap(a: float) -> float:
            return (a + np.pi) % (2.0 * np.pi) - np.pi

        result_x: list = [float(x[0])]
        result_y: list = [float(y[0])]

        for i in range(1, len(x) - 1):
            th_in  = float(np.arctan2(y[i] - y[i - 1], x[i] - x[i - 1]))
            th_out = float(np.arctan2(y[i + 1] - y[i], x[i + 1] - x[i]))
            delta = abs(_wrap(th_out - th_in))

            if delta < angle_thresh:
                result_x.append(float(x[i]))
                result_y.append(float(y[i]))
                continue

            in_len  = float(np.hypot(x[i] - x[i - 1], y[i] - y[i - 1]))
            out_len = float(np.hypot(x[i + 1] - x[i], y[i + 1] - y[i]))
            d_in  = min(blend_m, 0.45 * in_len)
            d_out = min(blend_m, 0.45 * out_len)

            p0 = np.array([x[i] - d_in  * np.cos(th_in),
                           y[i] - d_in  * np.sin(th_in)])
            p1 = np.array([float(x[i]), float(y[i])])  # control point (corner)
            p2 = np.array([x[i] + d_out * np.cos(th_out),
                           y[i] + d_out * np.sin(th_out)])

            ts = np.linspace(0.0, 1.0, n_arc)
            arc_x = (1.0 - ts) ** 2 * p0[0] + 2.0 * (1.0 - ts) * ts * p1[0] + ts ** 2 * p2[0]
            arc_y = (1.0 - ts) ** 2 * p0[1] + 2.0 * (1.0 - ts) * ts * p1[1] + ts ** 2 * p2[1]
            result_x.extend(arc_x.tolist())
            result_y.extend(arc_y.tolist())

        result_x.append(float(x[-1]))
        result_y.append(float(y[-1]))
        return np.array(result_x, dtype=float), np.array(result_y, dtype=float)

    def trajectory_generation(self, path, v_max=0.6, a_max=5, time_step=0.1,
                              rotate_in_place=True, w_rot_max=0.25, angle_threshold=0.3,final_heading = None):
        """Generate a trajectory from a 2xN path array.

        Parameters:
        - path: 2xN array of `[x; y]`. If `None`, creates a single-point
            trajectory at current posture.
        - v_max: Maximum forward speed used for segment timing (m/s).
        - a_max: Maximum acceleration (currently unused; reserved).
        - time_step: Nominal sample period (s).
        - rotate_in_place: Whether to add rotation sequences to align headings.
        - w_rot_max: Max angular speed during in-place rotations (rad/s).
        - angle_threshold: Minimal required heading error (rad) to rotate.
        - final_heading: Optional desired final heading (rad).

        Behavior:
        - Chooses the closest path point to `current_posture` then slices ahead.
        - Optionally prepends/appends in-place rotation samples.
        - Computes per-point heading, linear speed capped by `v_max`, and
            angular speed from heading differences; sets `self.t` per step.
        - Populates `self.x`, `self.y`, `self.theta`, `self.v`, `self.w`, `self.t`.

        Returns:
        - None. Side-effect: updates internal trajectory arrays and flags.
        """
        self.update_posture()
        if path is None:
            self.x = [self.current_posture[0]]
            self.y = [self.current_posture[1]]
            self.theta = [self.current_posture[2]]
            self.t = [0]
            return
        if not isinstance(path, np.ndarray):
            return
    
        robot_pos = np.array(self.current_posture[0:2])
        path_pts = path.T  # shape (N, 2)
        if path_pts.shape[0] == 0:
            self.x = [self.current_posture[0]]
            self.y = [self.current_posture[1]]
            self.theta = [self.current_posture[2]]
            self.t = [0]
            return

        # Slice the path to the part ahead of the robot by projecting the
        # robot onto each segment, then prepend the robot's own position so
        # the trajectory (and any in-place rotation) starts where the robot
        # actually is.  Snapping to the nearest VERTEX instead (old behaviour)
        # could pick a corner waypoint several metres behind the robot on a
        # long straight segment, making the controller loop back to reach it;
        # it also anchored the rotate-in-place samples at that vertex, so the
        # robot translated while "rotating in place".
        best_d = np.inf
        first_ahead = 0
        for i in range(max(1, path_pts.shape[0] - 1)):
            if i + 1 < path_pts.shape[0]:
                seg = path_pts[i + 1] - path_pts[i]
                seg_len2 = float(seg @ seg)
                frac = 0.0 if seg_len2 < 1e-12 else float(
                    np.clip((robot_pos - path_pts[i]) @ seg / seg_len2, 0.0, 1.0))
                proj = path_pts[i] + frac * seg
            else:  # single-point path
                frac = 0.0
                proj = path_pts[i]
            d = float(np.hypot(*(robot_pos - proj)))
            if d < best_d:
                best_d = d
                # Projection at the segment start means vertex i is still
                # ahead of (or beside) the robot; otherwise continue at i+1.
                first_ahead = i if frac <= 0.0 else i + 1
        ahead_pts = path_pts[first_ahead:]
        # Drop leading waypoints the robot is already standing on so the
        # first segment after prepending has a well-defined direction.
        while ahead_pts.shape[0] > 1 and float(np.hypot(*(ahead_pts[0] - robot_pos))) < 0.05:
            ahead_pts = ahead_pts[1:]
        path = np.vstack([robot_pos[None, :], ahead_pts]).T
        y = path[1, :]
        x = path[0, :]
        if x.size < 2:
            return

        # Round sharp corners with Bezier arcs so the robot approaches each
        # turn from the correct direction rather than cutting diagonally across
        # the inflation zone.  Applied to the sparse simplified waypoints BEFORE
        # densification so the dense points all lie on the smooth arc.
        # The `path` 2-D array is intentionally NOT updated here — Fix 7 and
        # alpha0 both read from `path` and must use the original geometry.
        x, y = self._smooth_path_corners(x, y, blend_m=self.corner_blend_m)

        # Densify long segments so the controller has a reference point every
        # ~0.4 m.  Without this, sparse corner-only waypoints (several metres
        # apart) give very weak cross-track correction force.
        max_seg_len = 0.4  # m
        dense_x, dense_y = [float(x[0])], [float(y[0])]
        for i in range(len(x) - 1):
            ddx = float(x[i + 1] - x[i])
            ddy = float(y[i + 1] - y[i])
            seg_length = float(np.hypot(ddx, ddy))
            if seg_length > max_seg_len:
                n_sub = int(np.ceil(seg_length / max_seg_len))
                for j in range(1, n_sub + 1):
                    t_frac = j / n_sub
                    dense_x.append(float(x[i]) + t_frac * ddx)
                    dense_y.append(float(y[i]) + t_frac * ddy)
            else:
                dense_x.append(float(x[i + 1]))
                dense_y.append(float(y[i + 1]))
        x = np.array(dense_x, dtype=float)
        y = np.array(dense_y, dtype=float)

        # Segment geometry on the densified path
        dx = x[1:] - x[:-1]
        dy = y[1:] - y[:-1]
        seg_len = np.hypot(dx, dy)
        seg_theta = np.arctan2(dy, dx)  # length = N-1

        # Current heading (fallback to first segment heading)
        try:
            init_heading = float(self.current_posture[2])
        except Exception:
            init_heading = float(seg_theta[0])

        # Helper: wrap angle to [-pi, pi]
        def wrap_pi(a):
            return (a + np.pi) % (2 * np.pi) - np.pi

        # Initial heading error relative to first segment
        alpha0 = wrap_pi(seg_theta[0] - init_heading)

        # Suppress in-place rotation only for near-goal overshoots: the first
        # segment now runs from the robot's position to the first waypoint
        # ahead, so a very short first segment (< 0.5 m) with a >90° heading
        # change means the robot just barely passed that waypoint/goal.  In
        # that case the feedback controller corrects it naturally (small
        # reverse + turn).  For long first segments with a large heading
        # change, keep the rotation so the robot aligns before moving.
        # Use the pre-densification first segment length so densification (which
        # caps segments at 0.4 m) does not accidentally suppress rotation.
        first_orig_pt = path[:, 0]  # robot position (prepended above)
        second_orig_pt = path[:, 1] if path.shape[1] > 1 else path[:, 0]
        first_seg_len = float(np.hypot(
            second_orig_pt[0] - first_orig_pt[0],
            second_orig_pt[1] - first_orig_pt[1],
        ))
        if rotate_in_place and abs(alpha0) > np.pi / 2 and first_seg_len < 0.5:
            rotate_in_place = False

        # Build initial in-place rotation sequence (multiple samples)
        rot_x, rot_y, rot_theta, rot_v, rot_w, rot_t = [], [], [], [], [], []
        if rotate_in_place and abs(alpha0) > angle_threshold:
            rotation_time = alpha0 / w_rot_max
            k = int(abs(rotation_time / time_step))

            theta_seq = np.linspace(init_heading, init_heading + alpha0, k, endpoint=True)

            rot_x = [x[0]] * k
            rot_y = [y[0]] * k
            rot_theta = theta_seq.tolist()
            rot_v = [0.0] * k
            # Use the correct sign so the robot always takes the short arc
            rot_w = [float(np.sign(alpha0)) * w_rot_max] * k
            rot_t = [float(time_step)] * k
            self.get_logger().debug(f"Initial rotate-in-place samples: {k}")

        final_rot_x, final_rot_y, final_rot_theta, final_rot_v, final_rot_w, final_rot_t = [], [], [], [], [], []
        if final_heading is not None:
            self.get_logger().debug(f"Final heading target: {final_heading}")
            alpha1 = wrap_pi(final_heading - seg_theta[-1])
            if rotate_in_place:
                # Limit angular velocity, compute number of steps
                rotation_time = alpha1/w_rot_max
                k = int(abs(rotation_time/time_step))
                buffer_k = 10
                buffer_x = [x[-1]] * buffer_k
                buffer_y = [y[-1]] * buffer_k
                buffer_v = [0.0] * buffer_k
                buffer_w = [0.0] * buffer_k  # hold heading during buffer, no spin
                buffer_t = [float(time_step)] * buffer_k
                buffer_theta = [seg_theta[-1]] * buffer_k

                # Headings from last segment heading -> target, include endpoint
                theta_seq = np.linspace(seg_theta[-1], seg_theta[-1] + alpha1, k, endpoint=True)

                final_rot_x = buffer_x + [x[-1]] * k
                final_rot_y = buffer_y + [y[-1]] * k
                final_rot_theta = buffer_theta + theta_seq.tolist()
                final_rot_v = buffer_v + [0.0] * k
                # Use the correct sign so the robot always takes the short arc
                final_rot_w = buffer_w + [float(np.sign(alpha1)) * w_rot_max] * k
                final_rot_t = buffer_t + [float(time_step)] * k

        # Per-point headings for the path (match x/y length)
        N = x.size
        theta_pts = np.empty(N, dtype=float)
        theta_pts[:-1] = seg_theta
        theta_pts[-1] = seg_theta[-1]

        # Trapezoidal velocity profile: ramp up from rest, cruise, ramp down to rest.
        # a_max drives the ramp distance: v_max^2 / (2*a_max). With the default
        # a_max=5 m/s^2 the ramp is ~3.6 cm and barely visible; set a_max to a
        # physically realistic value (e.g. 0.5 m/s^2) to get a visible profile.
        cum_dist = np.concatenate([[0.0], np.cumsum(seg_len)])  # length N
        dist_to_end = cum_dist[-1] - cum_dist
        v_accel = np.sqrt(2.0 * a_max * cum_dist)
        v_decel = np.sqrt(2.0 * a_max * dist_to_end)
        v_pts = np.minimum(np.minimum(v_accel, v_decel), v_max)
        v_pts[-1] = 0.0

        # Per-point angular speeds from consecutive headings (wrapped)
        w_pts = np.zeros(N, dtype=float)
        prev_theta = rot_theta[-1] if len(rot_theta) > 0 else init_heading
        w_pts[0] = wrap_pi(theta_pts[0] - prev_theta) / max(time_step, 1e-6)
        if N > 1:
            dth = theta_pts[1:] - theta_pts[:-1]
            dth = (dth + np.pi) % (2 * np.pi) - np.pi
            w_pts[1:] = dth / max(time_step, 1e-6)

        # Per-segment timing derived from the profiled average speed per segment
        t_pts = np.full(N, time_step)
        if N > 1:
            v_avg_seg = 0.5 * (v_pts[:-1] + v_pts[1:])
            for i in range(N - 1):
                if i < N - 2:
                    angle_diff = abs(wrap_pi(float(seg_theta[i + 1]) - float(seg_theta[i])))
                    t_pts[i] = max(
                        seg_len[i] / max(v_avg_seg[i], 1e-6),
                        angle_diff / max(w_rot_max, 1e-6),
                        time_step,
                    )
                else:
                    t_pts[i] = max(seg_len[i] / max(v_avg_seg[i], 1e-6), time_step)
        t_pts = t_pts.tolist()
        # Concatenate rotation samples + path samples
        self.x = np.array(rot_x + x.tolist() + final_rot_x, dtype=float)
        self.y = np.array(rot_y + y.tolist() + final_rot_y, dtype=float)
        self.theta = np.array(rot_theta + theta_pts.tolist() + final_rot_theta, dtype=float)
        self.v = np.round(np.array(rot_v + v_pts.tolist() + final_rot_v, dtype=float), 2)
        self.w = np.round(np.array(rot_w + w_pts.tolist() + final_rot_w, dtype=float), 2)
        self.t = np.array(rot_t + t_pts + final_rot_t,dtype=float)
        self.new = True
        #print(x)
        #print(y)
        #print(t)
    
    def simple_trajectory_generation(self,path,time):
        """Compute a simple trajectory with headings from a 2xN path.

        Parameters:
        - path: 2xN numpy array of `[x; y]`.
        - time: List/array of per-sample durations.

        Behavior:
        - Computes segment headings, assigns `theta`, and stores `x, y, t`.

        Returns:
        - None. Side-effect: updates `self.x`, `self.y`, `self.theta`, `self.t`.
        """
        y = path[1, :]
        x = path[0, :]
        if x.size < 2:
            return

        # Segment geometry
        dx = x[1:] - x[:-1]
        dy = y[1:] - y[:-1]
        seg_theta = np.arctan2(dy, dx)  # length = N-1
        N = x.size
        theta_pts = np.empty(N, dtype=float)
        theta_pts[:-1] = seg_theta
        theta_pts[-1] = seg_theta[-1]
        self.x = x
        self.y = y
        self.theta = theta_pts
        self.t = time
        self.get_logger().debug(f"Simple trajectory samples: {len(x)}")

    def to_list(self):
        """Return trajectory arrays as Python lists.

        Returns:
        - Tuple `(x, y, theta, v, w, t)` where each element is a list.
        """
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
    
    def receive_posture(self,msg):
        """Subscriber callback: update `current_posture` from an external topic.

        Parameters:
        - msg: `std_msgs/Float32MultiArray` with `[x, y, yaw]`.

        ROS topics:
        - Subscribes: `/walker_posture` (`std_msgs/Float32MultiArray`)

        Returns:
        - None. Side-effect: sets `self.current_posture`.
        """
        self.current_posture = msg.data

    def angle_difference(self,angle1,angle2):
        """Smallest signed difference between two angles (radians).

        Parameters:
        - angle1: First angle (rad).
        - angle2: Second angle (rad).

        Returns:
        - Difference `angle1 - angle2` wrapped to `(-pi, pi]`.
        """
        diff = (angle1-angle2)%(2*np.pi)
        if diff > np.pi:
            diff -= 2*np.pi
        return diff


def main(args=None):
    """ROS entry point: initialize node, set up IO, and spin.
    If you want to simulate trajectories, uncomment the p variable assignment lines and run simple_trajectory_generation instead of receiving from topic.

    Behavior:
    - Initializes `Trajectory_Generator` node.
    - Advertises publishers: `angular_velocity`, `linear_velocity`, `trajectory`.
    - Subscribes to `path` and `/walker_posture`.
    - If a new trajectory is generated, displays a plot (for debugging).

    ROS topics:
    - Subscribes: `path` (`std_msgs/Float32MultiArray`), `/walker_posture` (`std_msgs/Float32MultiArray`)
    - Publishes: `angular_velocity` (`std_msgs/Float64`), `linear_velocity` (`std_msgs/Float64`),
                 `trajectory` (`std_msgs/Float32MultiArray`)

    Returns:
    - None.
    """
    rclpy.init(args=args)
    gen = TrajectoryGenerator()
    '''t_s = 0.05
    current_ts = t_s
    k = 400
    t = np.linspace(0,20,int(k))
    p = 0.75 * np.stack([np.cos(0.05*2*np.pi*t)-1,np.sin(0.05*2*np.pi*t)]) #Circle
    #p = np.stack([np.linspace(0,0,len(t)),np.linspace(1.9999,2,len(t))])
    #p = np.array([p[1,:],-1*p[0,:]],dtype=np.float16)
    #gen.simple_trajectory_generation(p,np.ones(k)*t_s)
    gen.new = True
    #gen.publish_nav_path_from_state()'''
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
    




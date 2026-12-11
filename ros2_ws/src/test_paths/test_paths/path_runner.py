#!/usr/bin/env python3
"""Run predefined test paths through the trajectory/controller stack.

Generates a named shape (straight line, out-and-back, circle, square, zigzag)
anchored at the robot's CURRENT pose, publishes it directly on `/path`
(bypassing the D* planner — do NOT run `path_generation_node` alongside this,
it also publishes `/path` and the two will fight), then monitors progress via
TF `map -> base_footprint` and reports per-segment tracking statistics
(cross-track mean/RMS/max, duration).

Usage:
    ros2 run test_paths path_runner --ros-args -p shape:=circle -p radius:=1.0
    ros2 launch test_paths test_path_sim.launch.py shape:=square side:=2.0

Shapes and their parameters:
- straight      length
- out_and_back  length            (drives out, rotates 180°, returns, rotates back)
- circle        radius, direction (left|right; full circle back to start)
- square        side              (counter-clockwise loop back to start)
- zigzag        length, side      (side = lateral amplitude; tests corner blending)
"""
import math
from typing import List, Optional

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float32MultiArray, MultiArrayDimension
import tf2_ros


class Segment:
    """One published path plus the dense reference polyline used for stats."""

    def __init__(self, name: str, pts: np.ndarray, final_heading: Optional[float]):
        self.name = name
        self.pts = pts  # (N, 2) world coordinates
        self.final_heading = final_heading

        seg = np.diff(pts, axis=0)
        self.length = float(np.hypot(seg[:, 0], seg[:, 1]).sum())

        # Dense polyline (~5 cm spacing) for cross-track measurement
        dense = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            n = max(1, int(math.ceil(float(np.hypot(*(b - a))) / 0.05)))
            for j in range(1, n + 1):
                dense.append(a + (b - a) * (j / n))
        self.dense = np.asarray(dense)

        self.cross_track_samples: List[float] = []
        self.start_time_s: Optional[float] = None
        self.duration_s: float = 0.0

    def cross_track(self, x: float, y: float) -> float:
        d = self.dense - np.array([x, y])
        return float(np.min(np.hypot(d[:, 0], d[:, 1])))


def _line(a, b, spacing: float) -> np.ndarray:
    """Waypoints from a to b, spaced ~`spacing`, endpoints included."""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    n = max(1, int(math.ceil(float(np.hypot(*(b - a))) / spacing)))
    return np.array([a + (b - a) * (j / n) for j in range(n + 1)])


def _polyline(vertices, spacing: float) -> np.ndarray:
    pts = [np.asarray(vertices[0], dtype=float)]
    for a, b in zip(vertices[:-1], vertices[1:]):
        pts.extend(_line(a, b, spacing)[1:])
    return np.asarray(pts)


class PathRunner(Node):
    def __init__(self):
        super().__init__('path_runner')
        self.declare_parameter('shape', 'straight')
        self.declare_parameter('length', 3.0)          # m
        self.declare_parameter('radius', 1.0)          # m
        self.declare_parameter('side', 2.0)            # m (square side / zigzag amplitude)
        self.declare_parameter('direction', 'left')    # circle direction
        self.declare_parameter('waypoint_spacing', 0.6)  # m; keep >= 0.5 so the
        # trajectory generator's overshoot heuristic never suppresses a wanted
        # 180° rotate-in-place (it checks the robot->first-waypoint distance)
        self.declare_parameter('goal_tolerance', 0.3)  # m, segment completion
        self.declare_parameter('settle_time', 2.0)     # s between segments
        self.declare_parameter('timeout_per_segment', 0.0)  # s, 0 = auto

        self.shape = self.get_parameter('shape').value
        self.length = float(self.get_parameter('length').value)
        self.radius = float(self.get_parameter('radius').value)
        self.side = float(self.get_parameter('side').value)
        self.direction = self.get_parameter('direction').value
        self.spacing = float(self.get_parameter('waypoint_spacing').value)
        self.goal_tolerance = float(self.get_parameter('goal_tolerance').value)
        self.settle_time = float(self.get_parameter('settle_time').value)
        self.timeout_param = float(self.get_parameter('timeout_per_segment').value)

        self.path_pub = self.create_publisher(Float32MultiArray, '/path', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, node=self)

        self.state = 'WAIT_TF'
        self.segments: List[Segment] = []
        self.seg_index = 0
        self.traveled = 0.0
        self.prev_pos: Optional[np.ndarray] = None
        self.segment_deadline: float = 0.0
        self.settle_until: float = 0.0
        self.failures = 0
        self.timer = self.create_timer(0.1, self._tick)

    # ---------- shape generation ----------

    def _build_segments(self, x0: float, y0: float, yaw0: float) -> List[Segment]:
        c, s = math.cos(yaw0), math.sin(yaw0)

        def to_world(pts_local: np.ndarray) -> np.ndarray:
            R = np.array([[c, -s], [s, c]])
            return pts_local @ R.T + np.array([x0, y0])

        L, Rr, S, sp = self.length, self.radius, self.side, self.spacing
        specs = []  # (name, local pts, local final heading or None)

        if self.shape == 'straight':
            specs = [('straight', _line((0, 0), (L, 0), sp), None)]
        elif self.shape == 'out_and_back':
            specs = [
                ('out', _line((0, 0), (L, 0), sp), None),
                ('back', _line((L, 0), (0, 0), sp), 0.0),
            ]
        elif self.shape == 'circle':
            sign = -1.0 if self.direction == 'right' else 1.0
            n = max(12, int(math.ceil(2 * math.pi * Rr / min(0.3, sp))))
            ts = np.linspace(0.0, 2 * math.pi, n + 1)
            pts = np.stack([Rr * np.sin(ts), sign * Rr * (1 - np.cos(ts))], axis=1)
            specs = [('circle', pts, 0.0)]
        elif self.shape == 'square':
            corners = [(0, 0), (S, 0), (S, S), (0, S), (0, 0)]
            specs = [('square', _polyline(corners, sp), 0.0)]
        elif self.shape == 'zigzag':
            vertices = [(0, 0), (L * 0.25, S), (L * 0.75, -S), (L, 0)]
            specs = [('zigzag', _polyline(vertices, sp), None)]
        else:
            raise ValueError(f"Unknown shape '{self.shape}'")

        return [
            Segment(name, to_world(np.asarray(pts, dtype=float)),
                    None if fh is None else yaw0 + fh)
            for name, pts, fh in specs
        ]

    # ---------- ROS plumbing ----------

    def _lookup_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', Time(clock_type=self.get_clock().clock_type))
            q = tf.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            return (tf.transform.translation.x, tf.transform.translation.y, yaw)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return None

    def _publish_segment(self, seg: Segment) -> None:
        ma = Float32MultiArray()
        dim = MultiArrayDimension()
        dim.label = 'height'
        rows = [seg.pts[:, 0], seg.pts[:, 1]]
        if seg.final_heading is not None:
            yaw_row = np.zeros(len(seg.pts))
            yaw_row[-1] = seg.final_heading
            rows.append(yaw_row)
        dim.size = len(rows)
        dim.stride = 2
        ma.layout.dim.append(dim)
        ma.layout.data_offset = 0
        ma.data = [float(v) for row in rows for v in row]
        self.path_pub.publish(ma)

        n = len(seg.pts)
        self.get_logger().info(
            f"Segment '{seg.name}': {n} waypoints, {seg.length:.2f} m"
            + (f", final heading {math.degrees(seg.final_heading):.0f}°"
               if seg.final_heading is not None else ""))

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _start_segment(self, index: int) -> None:
        self.seg_index = index
        seg = self.segments[index]
        self.traveled = 0.0
        self.prev_pos = None
        seg.start_time_s = self._now_s()
        timeout = self.timeout_param if self.timeout_param > 0 else (
            seg.length / 0.15 + 30.0)  # generous: ramps + in-place rotations
        self.segment_deadline = seg.start_time_s + timeout
        self._publish_segment(seg)
        self.state = 'RUN'

    def _report_segment(self, seg: Segment, ok: bool) -> None:
        xs = np.asarray(seg.cross_track_samples)
        if xs.size:
            stats = (f"cross-track mean {xs.mean():.3f} m, "
                     f"RMS {np.sqrt((xs ** 2).mean()):.3f} m, max {xs.max():.3f} m")
        else:
            stats = 'no samples'
        verdict = 'DONE' if ok else 'TIMEOUT'
        self.get_logger().info(
            f"[{verdict}] '{seg.name}' in {seg.duration_s:.1f} s — {stats}")
        if not ok:
            self.failures += 1

    # ---------- main state machine ----------

    def _tick(self) -> None:
        pose = self._lookup_pose()

        if self.state == 'WAIT_TF':
            if pose is None:
                return
            x0, y0, yaw0 = pose
            self.segments = self._build_segments(x0, y0, yaw0)
            n_pub = len(self.get_publishers_info_by_topic('/path'))
            if n_pub > 1:
                self.get_logger().warn(
                    f"/path has {n_pub} publishers — is path_generation_node "
                    "running? It will fight the test paths; stop it first.")
            self.get_logger().info(
                f"Running '{self.shape}' from ({x0:.2f}, {y0:.2f}, "
                f"{math.degrees(yaw0):.0f}°): {len(self.segments)} segment(s)")
            self._start_segment(0)
            return

        if self.state == 'SETTLE':
            if self._now_s() >= self.settle_until:
                self._start_segment(self.seg_index + 1)
            return

        if self.state != 'RUN' or pose is None:
            return

        seg = self.segments[self.seg_index]
        x, y, _ = pose
        p = np.array([x, y])
        if self.prev_pos is not None:
            self.traveled += float(np.hypot(*(p - self.prev_pos)))
        self.prev_pos = p

        if self.traveled > 0.05:  # started moving: record tracking error
            seg.cross_track_samples.append(seg.cross_track(x, y))

        now = self._now_s()
        seg.duration_s = now - seg.start_time_s
        dist_to_end = float(np.hypot(*(p - seg.pts[-1])))
        # Loops start and end at the same point, so require real progress
        # before the completion check arms.
        done = self.traveled >= 0.5 * seg.length and dist_to_end < self.goal_tolerance
        timed_out = now > self.segment_deadline

        if done or timed_out:
            self._report_segment(seg, ok=done)
            if self.seg_index + 1 < len(self.segments) and done:
                self.settle_until = now + self.settle_time
                self.state = 'SETTLE'
            else:
                self._finish()

    def _finish(self) -> None:
        all_xt = [v for s in self.segments for v in s.cross_track_samples]
        if all_xt:
            xs = np.asarray(all_xt)
            self.get_logger().info(
                f"Overall: {len(self.segments)} segment(s), failures={self.failures}, "
                f"cross-track RMS {np.sqrt((xs ** 2).mean()):.3f} m, max {xs.max():.3f} m")
        self.state = 'DONE'
        self.timer.cancel()
        # Leave the process; the controller stops on its own at the last pose.
        raise SystemExit(1 if self.failures else 0)


def main(args=None):
    rclpy.init(args=args)
    node = PathRunner()
    code = 0
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit) as e:
        if isinstance(e, SystemExit) and e.code:
            code = int(e.code)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    raise SystemExit(main())

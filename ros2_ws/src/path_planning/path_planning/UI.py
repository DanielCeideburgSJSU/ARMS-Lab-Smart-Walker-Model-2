#!/usr/bin/env python3
"""
Interactive PyQt5 UI for visualizing local occupancy, robot pose, and planned path.

ROS topics:
- Subscribes: `/path_local` (`std_msgs/Float32MultiArray`) — local tile path [xs..., ys...]
- Subscribes: `/local_view` (`path_planning/LocalView`) — local free/obstacles/inflated + size
- Subscribes: `/view_transform` (`std_msgs/Float32MultiArray`) — [origin_x, origin_y, ox, oy, resolution]
- Publishes: `/goal_posture` (`std_msgs/Float32MultiArray`) — two points → position and heading

Notes:
- TF `map` → `base_footprint` is used to render the robot posture.
- Planning is performed in a separate node; this module only visualizes and sets goals.
- Qt owns the main thread; ROS2 executor spins on a background daemon thread.
- WorldSnapshot captures all world geometry under one lock acquisition so rendering
  is never affected by concurrent view-transform updates (eliminates teleport artifacts).
"""
from __future__ import annotations
import math
import sys
import threading
from dataclasses import dataclass
from typing import Dict, List, Optional, Set, Tuple

import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Duration, Time
from std_msgs.msg import Float32MultiArray
from walker_interfaces.msg import LocalView
import tf2_ros

from PyQt5.QtCore import Qt, QPoint, QTimer
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPixmap, QPolygon
from PyQt5.QtWidgets import QApplication, QWidget

Coord = Tuple[int, int]


@dataclass(frozen=True)
class UIConfig:
    window_width_px: int
    window_height_px: int
    local_view_tiles_w: int
    local_view_tiles_h: int
    fps: float
    map_resolution: float
    map_origin_x: float
    map_origin_y: float
    robot_width: float
    robot_length: float
    use_inflation: bool

    @property
    def tile_size_px(self) -> float:
        width_px = self.window_width_px / max(1, self.local_view_tiles_w)
        height_px = self.window_height_px / max(1, self.local_view_tiles_h)
        return max(1.0, min(width_px, height_px))

    @classmethod
    def from_node(cls, node: Node) -> "UIConfig":
        node.declare_parameter("window_width_px", 800)
        node.declare_parameter("window_height_px", 800)
        node.declare_parameter("local_view_tiles_w", 200)
        node.declare_parameter("local_view_tiles_h", 200)
        node.declare_parameter("ui_fps", 30.0)
        node.declare_parameter("map_resolution", 0.2)
        node.declare_parameter("map_origin_x", 0.0)
        node.declare_parameter("map_origin_y", 0.0)
        node.declare_parameter("robot_width", 0.71)
        node.declare_parameter("robot_length", 0.78)
        node.declare_parameter("use_inflation", True)

        return cls(
            window_width_px=int(node.get_parameter("window_width_px").value),
            window_height_px=int(node.get_parameter("window_height_px").value),
            local_view_tiles_w=int(node.get_parameter("local_view_tiles_w").value),
            local_view_tiles_h=int(node.get_parameter("local_view_tiles_h").value),
            fps=float(node.get_parameter("ui_fps").value),
            map_resolution=float(node.get_parameter("map_resolution").value),
            map_origin_x=float(node.get_parameter("map_origin_x").value),
            map_origin_y=float(node.get_parameter("map_origin_y").value),
            robot_width=float(node.get_parameter("robot_width").value),
            robot_length=float(node.get_parameter("robot_length").value),
            use_inflation=bool(node.get_parameter("use_inflation").value),
        )


@dataclass
class WorldSnapshot:
    """Frozen copy of all World geometry fields needed for rendering.

    Captured under _lock in one atomic read so that concurrent view-transform
    updates cannot cause pixel-coordinate inconsistencies mid-frame.
    """
    view_h: int
    view_w: int
    view_origin_global: Tuple[int, int]
    grid_resolution: float
    grid_origin_x: float
    grid_origin_y: float
    window_width_px: int
    window_height_px: int

    def tile_size_px(self) -> float:
        w = self.window_width_px / max(1, self.view_w)
        h = self.window_height_px / max(1, self.view_h)
        return max(1.0, min(w, h))

    def _view_padding_px(self) -> Tuple[float, float]:
        t = self.tile_size_px()
        return (
            max(0.0, (self.window_width_px - self.view_w * t) * 0.5),
            max(0.0, (self.window_height_px - self.view_h * t) * 0.5),
        )

    def local_to_pixel(self, lx: int, ly: int) -> Tuple[float, float]:
        t = self.tile_size_px()
        px, py = self._view_padding_px()
        return (-ly * t + self.view_w * t + px, -lx * t + self.view_h * t + py)

    def world_to_pixel(self, wx: float, wy: float) -> Tuple[float, float]:
        gx = int(math.floor((wx - self.grid_origin_x) / self.grid_resolution))
        gy = int(math.floor((wy - self.grid_origin_y) / self.grid_resolution))
        ox, oy = self.view_origin_global
        return self.local_to_pixel(gx - ox, gy - oy)

    def world_to_local(self, wx: float, wy: float) -> Tuple[int, int]:
        gx = int(math.floor((wx - self.grid_origin_x) / self.grid_resolution))
        gy = int(math.floor((wy - self.grid_origin_y) / self.grid_resolution))
        ox, oy = self.view_origin_global
        return gx - ox, gy - oy

    def pixel_to_local(self, xp: float, yp: float) -> Tuple[int, int]:
        t = self.tile_size_px()
        px, py = self._view_padding_px()
        return (int(self.view_h - (yp - py) // t), int(self.view_w - (xp - px) // t))

    def in_local_bounds(self, lx: int, ly: int) -> bool:
        return 0 <= lx < self.view_w and 0 <= ly < self.view_h

    def local_to_world_center(self, lx: int, ly: int) -> Tuple[float, float]:
        ox, oy = self.view_origin_global
        gx, gy = lx + ox, ly + oy
        return (
            self.grid_origin_x + (gx + 0.5) * self.grid_resolution,
            self.grid_origin_y + (gy + 0.5) * self.grid_resolution,
        )


class World:
    def __init__(self, config: UIConfig):
        self.window_width_px = config.window_width_px
        self.window_height_px = config.window_height_px
        self.view_w = config.local_view_tiles_w
        self.view_h = config.local_view_tiles_h
        self.view_origin_global = (0, 0)
        self.local_obstacles: Set[Tuple[int, int]] = set()
        self.local_free: Set[Tuple[int, int]] = set()
        self.grid_resolution = config.map_resolution
        self.grid_origin_x = config.map_origin_x
        self.grid_origin_y = config.map_origin_y
        self.grid_width = 0
        self.grid_height = 0
        self.inflated_obs: Set[Tuple[int, int]] = set()
        self.safety_inflated_obs: Set[Tuple[int, int]] = set()
        self.inflated_cost: Dict[Tuple[int, int], float] = {}
        self._inflation_offsets_cache: Dict[int, List[Tuple[int, int]]] = {}
        self._inflation_radius_cells: Optional[int] = None
        self._inflation_processed: Set[Tuple[int, int]] = set()
        self.map_version: int = 0
        self.inflated_version: int = 0
        self.goal = (self.view_w // 2, self.view_h // 2)
        self.start = (0, 0)

    def snapshot(self) -> WorldSnapshot:
        """Return a frozen copy of all geometry fields. Call under _lock."""
        return WorldSnapshot(
            view_h=self.view_h,
            view_w=self.view_w,
            view_origin_global=self.view_origin_global,
            grid_resolution=self.grid_resolution,
            grid_origin_x=self.grid_origin_x,
            grid_origin_y=self.grid_origin_y,
            window_width_px=self.window_width_px,
            window_height_px=self.window_height_px,
        )


class Robot:
    def __init__(self, pos: Coord):
        self.cont_pos: Tuple[float, float] = (float(pos[0]), float(pos[1]))
        self.heading: float = np.pi

    def update_posture(self, pos: Tuple[float, float], heading: float):
        self.cont_pos = pos
        self.heading = heading


class DStarROS(Node):
    def __init__(self):
        super().__init__('dstar_ros_ui')
        self.config = UIConfig.from_node(self)
        self.world = World(self.config)
        self.robot = Robot(self.world.start)
        self._lock = threading.RLock()
        self._io_cb_group = ReentrantCallbackGroup()
        self._qos_default = QoSProfile(depth=1)
        self._qos_latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.robot.update_posture((0.0, 0.0), 0)
        self.path_sub = self.create_subscription(
            Float32MultiArray, "/path_local", self.path_callback,
            self._qos_default, callback_group=self._io_cb_group)
        self.local_view_sub = self.create_subscription(
            LocalView, "/local_view", self.local_view_callback,
            self._qos_latched, callback_group=self._io_cb_group)
        self.view_transform_sub = self.create_subscription(
            Float32MultiArray, "/view_transform", self.view_transform_callback,
            self._qos_latched, callback_group=self._io_cb_group)
        self.goal_pub = self.create_publisher(Float32MultiArray, "/goal_posture", self._qos_default)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, node=self)
        self.current_path_local: List[Tuple[int, int]] = []
        self.have_map = False
        self.use_inflation = self.config.use_inflation
        self.goal_posture: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._shutting_down = False

    def path_callback(self, msg: Float32MultiArray):
        if self._shutting_down:
            return
        with self._lock:
            data = list(msg.data)
            if not data:
                self.current_path_local = []
                return
            if len(data) % 2 == 0:
                N = len(data) // 2
                xs, ys = data[:N], data[N:]
                if len(xs) == len(ys) and xs:
                    try:
                        self.current_path_local = [
                            (int(round(xs[i])), int(round(ys[i]))) for i in range(len(xs))
                        ]
                        return
                    except Exception:
                        pass
            try:
                arr = np.array(data, dtype=float).reshape((-1, 2))
                self.current_path_local = [(int(round(p[0])), int(round(p[1]))) for p in arr]
            except Exception:
                self.current_path_local = []

    def view_transform_callback(self, msg: Float32MultiArray):
        if self._shutting_down:
            return
        with self._lock:
            d = list(msg.data)
            if len(d) >= 5:
                origin_x, origin_y = float(d[0]), float(d[1])
                ox, oy = int(round(d[2])), int(round(d[3]))
                res = float(d[4])
                self.world.grid_resolution = res
                self.world.grid_origin_x = origin_x - ox * res
                self.world.grid_origin_y = origin_y - oy * res
                self.world.view_origin_global = (ox, oy)

    def local_view_callback(self, msg: LocalView):
        if self._shutting_down:
            return

        # Build sets outside the lock — parsing 40 K+ pairs is the expensive part.
        def _pairs_to_set(arr) -> Set[Tuple[int, int]]:
            out: Set[Tuple[int, int]] = set()
            for i in range(0, len(arr) - 1, 2):
                try:
                    out.add((int(arr[i]), int(arr[i + 1])))
                except Exception:
                    continue
            return out

        w, h = int(msg.width), int(msg.height)
        local_free      = _pairs_to_set(msg.free)
        local_obs       = _pairs_to_set(msg.obstacles)
        inflated        = _pairs_to_set(msg.inflated)
        safety_inflated = _pairs_to_set(msg.safety_inflated)

        # Lock only for the fast swap.
        with self._lock:
            self.world.view_w = w
            self.world.view_h = h
            self.world.local_free          = local_free
            self.world.local_obstacles     = local_obs
            self.world.inflated_obs        = inflated
            self.world.safety_inflated_obs = safety_inflated
            self.world.map_version += 1
            self.have_map = True

    def publish_goal_posture(self):
        ma = Float32MultiArray()
        with self._lock:
            ma.data = list(self.goal_posture)
        self.goal_pub.publish(ma)

    def _tf_quat_to_yaw(self, q) -> float:
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def set_goal_posture(self, goal_points):
        self.world.goal = goal_points[0]
        orientation = np.arctan2(
            goal_points[1][1] - goal_points[0][1],
            goal_points[1][0] - goal_points[0][0],
        )
        self.goal_posture = (self.world.goal[0], self.world.goal[1], orientation)

    def update_robot_posture(self, pos: Tuple[float, float], heading: float):
        with self._lock:
            self.robot.update_posture(pos, heading)

    def update_robot_posture_tf(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                "map", "base_footprint",
                Time(clock_type=self.get_clock().clock_type),
                Duration(seconds=0),
            )
            x = tf.transform.translation.x
            y = tf.transform.translation.y
            yaw = self._tf_quat_to_yaw(tf.transform.rotation)
            self.update_robot_posture((x, y), yaw)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            pass

    def stop(self):
        self._shutting_down = True


class UIWidget(QWidget):
    # Tile type index → RGB colour
    _TILE_COLORS = np.array([
        [30,  30,  30 ],  # 0: background
        [180, 180, 180],  # 1: free
        [255, 165, 0  ],  # 2: inflated (planning zone)
        [220, 60,  60 ],  # 3: safety zone
        [255, 0,   0  ],  # 4: obstacle
    ], dtype=np.uint8)

    def __init__(self, node: DStarROS):
        super().__init__()
        self.node = node
        self.current_goal_points: List[Tuple[float, float]] = []
        self.setWindowTitle("Path Planning UI")
        self.setFixedSize(node.config.window_width_px, node.config.window_height_px)
        self._map_pixmap: Optional[QPixmap] = None
        self._cached_map_version: int = -1
        # Background rebuild handoff — written by worker thread, read on main thread.
        self._pending_map: Optional[tuple] = None   # (version, raw_bytes, w, h)
        self._rebuild_in_progress: bool = False

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(int(1000 / node.config.fps))

    def _tick(self):
        self.node.update_robot_posture_tf()
        # Kick off a background rebuild when the map changed and none is running.
        with self.node._lock:
            current_version = self.node.world.map_version
        if (current_version != self._cached_map_version
                and not self._rebuild_in_progress
                and self._pending_map is None):
            with self.node._lock:
                snap        = self.node.world.snapshot()
                local_free  = set(self.node.world.local_free)
                local_obs   = set(self.node.world.local_obstacles)
                local_infl  = set(self.node.world.inflated_obs)
                local_safe  = set(self.node.world.safety_inflated_obs)
            self._rebuild_in_progress = True
            threading.Thread(
                target=self._rebuild_worker,
                args=(current_version, snap, local_free, local_obs, local_infl, local_safe),
                daemon=True,
            ).start()
        self.update()

    def _rebuild_worker(
        self,
        version: int,
        snap: WorldSnapshot,
        local_free: set,
        local_obs: set,
        local_inflated: set,
        local_safety: set,
    ) -> None:
        """Build map image bytes on a background thread. Called by _tick."""
        try:
            w, h = snap.window_width_px, snap.window_height_px
            tile_px = max(1, int(round(snap.tile_size_px())))
            pad_x = int(snap._view_padding_px()[0])
            pad_y = int(snap._view_padding_px()[1])

            N_rows = snap.view_h + 1
            N_cols = snap.view_w + 1
            tile_type = np.zeros((N_rows, N_cols), dtype=np.uint8)

            def _set(tiles: set, val: int) -> None:
                if not tiles:
                    return
                arr = np.array(list(tiles), dtype=np.int32)
                ri = snap.view_h - arr[:, 0]
                ci = snap.view_w - arr[:, 1]
                mask = (ri >= 0) & (ri < N_rows) & (ci >= 0) & (ci < N_cols)
                tile_type[ri[mask], ci[mask]] = val

            _set(local_free, 1)
            if self.node.use_inflation:
                _set(local_inflated - local_obs, 2)
                _set(local_safety  - local_obs, 3)
            _set(local_obs, 4)

            scaled = np.repeat(
                np.repeat(self._TILE_COLORS[tile_type], tile_px, axis=0),
                tile_px, axis=1,
            )

            img = np.full((h, w, 3), 30, dtype=np.uint8)
            view_h_px = snap.view_h * tile_px
            view_w_px = snap.view_w * tile_px
            src = scaled[:view_h_px, :view_w_px]
            r0, c0 = pad_y, pad_x
            r1, c1 = r0 + view_h_px, c0 + view_w_px
            r0c, r1c = max(r0, 0), min(r1, h)
            c0c, c1c = max(c0, 0), min(c1, w)
            img[r0c:r1c, c0c:c1c] = src[r0c - r0:r1c - r0, c0c - c0:c1c - c0]

            self._pending_map = (version, img.tobytes(), w, h)
        finally:
            self._rebuild_in_progress = False

    def paintEvent(self, event):
        node = self.node

        # Consume any finished background rebuild (QPixmap must be on main thread).
        pending = self._pending_map
        if pending is not None:
            self._pending_map = None
            version, raw_bytes, w, h = pending
            qimg = QImage(raw_bytes, w, h, 3 * w, QImage.Format_RGB888)
            self._map_pixmap = QPixmap.fromImage(qimg)
            self._cached_map_version = version

        # Snapshot all rendering state atomically under one lock acquisition.
        with node._lock:
            snap               = node.world.snapshot()
            current_path_local = list(node.current_path_local)
            robot_pos          = node.robot.cont_pos
            robot_heading      = node.robot.heading
            goal_posture       = node.goal_posture
        current_goal_points = list(self.current_goal_points)

        # Trim path: discard waypoints the robot has already passed.
        if current_path_local:
            rlx, rly = snap.world_to_local(*robot_pos)
            best_idx, best_d = 0, float('inf')
            for i, (lx, ly) in enumerate(current_path_local):
                d = (lx - rlx) ** 2 + (ly - rly) ** 2
                if d < best_d:
                    best_d, best_idx = d, i
            current_path_local = current_path_local[best_idx:]

        painter = QPainter(self)
        if self._map_pixmap is not None:
            painter.drawPixmap(0, 0, self._map_pixmap)
        else:
            painter.fillRect(self.rect(), QColor(30, 30, 30))

        if len(current_path_local) > 1:
            painter.setPen(QPen(QColor(255, 255, 0), 2))
            for i in range(1, len(current_path_local)):
                px0, py0 = snap.local_to_pixel(*current_path_local[i - 1])
                px1, py1 = snap.local_to_pixel(*current_path_local[i])
                painter.drawLine(int(px0), int(py0), int(px1), int(py1))

        robot_px, robot_py = snap.world_to_pixel(*robot_pos)
        self._draw_robot_helper(painter, snap, robot_px, robot_py, robot_heading,
                                QColor(0, 255, 0), QColor(0, 200, 255))
        self._draw_goal(painter, snap, current_goal_points, goal_posture)
        painter.end()

    def _draw_robot_helper(
        self,
        painter: QPainter,
        snap: WorldSnapshot,
        robot_px: float,
        robot_py: float,
        theta: float,
        color_poly: QColor = QColor(0, 255, 0),
        color_arrow: QColor = QColor(0, 200, 255),
    ):
        if robot_px < 0 or robot_py < 0:
            return
        node = self.node
        cos_t = math.cos(theta + math.pi / 2)
        sin_t = math.sin(theta + math.pi / 2)
        tile_px = snap.tile_size_px()
        width_px  = (node.config.robot_width  / snap.grid_resolution) * tile_px
        length_px = (node.config.robot_length / snap.grid_resolution) * tile_px
        hw, hl = width_px / 2.0, length_px / 2.0
        center_off_x = hl * cos_t
        center_off_y = -hl * sin_t
        cx = robot_px + center_off_x
        cy = robot_py + center_off_y
        pts = []
        for lx, ly in [(+hl, +hw), (+hl, -hw), (-hl, -hw), (-hl, +hw)]:
            dx = lx * cos_t + ly * sin_t
            dy = -lx * sin_t + ly * cos_t
            pts.append(QPoint(int(cx + dx), int(cy + dy)))
        painter.setPen(QPen(color_poly, 2))
        painter.setBrush(Qt.NoBrush)
        painter.drawPolygon(QPolygon(pts))
        painter.setPen(QPen(color_arrow, 3))
        painter.drawLine(int(cx), int(cy), int(cx + center_off_x), int(cy + center_off_y))
        painter.setPen(Qt.NoPen)
        painter.setBrush(color_poly)
        painter.drawEllipse(int(robot_px) - 3, int(robot_py) - 3, 6, 6)

    def _draw_goal(
        self,
        painter: QPainter,
        snap: WorldSnapshot,
        current_goal_points: list,
        goal_posture: Tuple[float, float, float],
    ):
        if len(current_goal_points) != 1:
            # Draw the committed goal as a robot-shaped marker.
            px, py = snap.world_to_pixel(goal_posture[0], goal_posture[1])
            self._draw_robot_helper(painter, snap, px, py, goal_posture[2],
                                    QColor(255, 0, 0), QColor(0, 0, 255))
        else:
            # First click placed — show a dot until the second click arrives.
            px, py = snap.world_to_pixel(*current_goal_points[0])
            painter.setPen(Qt.NoPen)
            painter.setBrush(QColor(255, 0, 0))
            painter.drawEllipse(int(px) - 10, int(py) - 10, 20, 20)

    def mousePressEvent(self, event):
        if event.button() != Qt.LeftButton:
            return
        node = self.node
        mx, my = event.x(), event.y()
        with node._lock:
            snap = node.world.snapshot()
        lx, ly = snap.pixel_to_local(mx, my)
        if not snap.in_local_bounds(lx, ly):
            return
        goal_point = snap.local_to_world_center(lx, ly)
        self.current_goal_points.append(goal_point)
        if len(self.current_goal_points) == 2:
            with node._lock:
                node.set_goal_posture(self.current_goal_points)
            self.current_goal_points = []
            node.publish_goal_posture()

    def closeEvent(self, event):
        self._timer.stop()
        self.node.stop()
        event.accept()


def main(args=None):
    rclpy.init(args=args)
    node = DStarROS()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    ros_thread = threading.Thread(target=executor.spin, daemon=True)
    ros_thread.start()

    app = QApplication(sys.argv)
    widget = UIWidget(node)
    widget.show()

    try:
        app.exec_()
    finally:
        node.stop()
        executor.remove_node(node)
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        ros_thread.join(timeout=3.0)


if __name__ == "__main__":
    main()

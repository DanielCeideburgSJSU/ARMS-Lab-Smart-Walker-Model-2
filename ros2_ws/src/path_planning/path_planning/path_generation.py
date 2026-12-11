#!/usr/bin/env python3
"""
D* Lite-based path planning with local view management and ROS integration.

Topics:
- Subscribes: `/map` (`nav_msgs/OccupancyGrid`), `/goal_posture` (`std_msgs/Float32MultiArray`).
- Publishes: `/local_view` (`walker_interfaces/LocalView`, latch), `/view_transform` (`std_msgs/Float32MultiArray`, latch),
  `/path` (`std_msgs/Float32MultiArray`), `/path_local` (`std_msgs/Float32MultiArray`).

Classes:
- `World`: Global map, local window, conversions, obstacle inflation.
- `Robot`: Continuous robot posture `(x, y, yaw)`.
- `DStarROS`: ROS orchestration: TF posture, planning, and publishing.
"""
from __future__ import annotations
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time, Duration
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import Float32MultiArray, MultiArrayDimension
from nav_msgs.msg import OccupancyGrid
from typing import Tuple, Set, List, Optional, Dict
from dataclasses import dataclass
from walker_interfaces.msg import LocalView
from path_planning.dstar_lite import DStarLite, Coord
import math
import tf2_ros
import threading


@dataclass(frozen=True)
class PlannerConfig:
    local_view_tiles_w: int
    local_view_tiles_h: int
    window_width_px: int
    window_height_px: int
    map_resolution: float
    map_origin_x: float
    map_origin_y: float
    robot_width: float
    robot_length: float
    planner_period_s: float
    local_view_publish_interval: float
    inflation_radius_m: float
    use_inflation: bool

    @classmethod
    def from_node(cls, node: Node) -> "PlannerConfig":
        node.declare_parameter("window_width_px", 800)
        node.declare_parameter("window_height_px", 800)
        node.declare_parameter("local_view_tiles_w", 200)
        node.declare_parameter("local_view_tiles_h", 200)
        node.declare_parameter("map_resolution", 0.2)
        node.declare_parameter("map_origin_x", 0.0)
        node.declare_parameter("map_origin_y", 0.0)
        node.declare_parameter("robot_width", 0.71)
        node.declare_parameter("robot_length", 0.78)
        node.declare_parameter("planner_period_s", 0.1)
        node.declare_parameter("local_view_publish_interval", 0.15)
        node.declare_parameter("inflation_radius_m", 0.6)
        node.declare_parameter("use_inflation", True)

        return cls(
            local_view_tiles_w=int(node.get_parameter("local_view_tiles_w").value),
            local_view_tiles_h=int(node.get_parameter("local_view_tiles_h").value),
            window_width_px=int(node.get_parameter("window_width_px").value),
            window_height_px=int(node.get_parameter("window_height_px").value),
            map_resolution=float(node.get_parameter("map_resolution").value),
            map_origin_x=float(node.get_parameter("map_origin_x").value),
            map_origin_y=float(node.get_parameter("map_origin_y").value),
            robot_width=float(node.get_parameter("robot_width").value),
            robot_length=float(node.get_parameter("robot_length").value),
            planner_period_s=float(node.get_parameter("planner_period_s").value),
            local_view_publish_interval=float(node.get_parameter("local_view_publish_interval").value),
            inflation_radius_m=float(node.get_parameter("inflation_radius_m").value),
            use_inflation=bool(node.get_parameter("use_inflation").value),
        )

class World:
    def __init__(self, config: PlannerConfig):
        """Initialize world/local view management and map metadata.

        Parameters:
        - view_w: Local window width in tiles.
        - view_h: Local window height in tiles.

        Maintains:
        - Global obstacle/free/unknown sets from `/map`.
        - Local window sets, origin, and conversions.
        - Inflation caches for obstacle growth.
        """
        # Local planning window size (in tiles)
        self.view_w = config.local_view_tiles_w
        self.view_h = config.local_view_tiles_h
        
        # Global map storage (unbounded) - keys are global tile coords (gx, gy)
        self.global_obstacles: Set[Tuple[int, int]] = set()
        self.global_free: Set[Tuple[int, int]] = set()
        self.global_unknown: Set[Tuple[int, int]] = set()
        
        # Current view window origin in global coords
        # view_origin_global[0], view_origin_global[1] is the global tile at local (0,0)
        self.view_origin_global = (0, 0)
        
        # Local view sets (for rendering and planning) - local coords [0..view_w), [0..view_h)
        self.local_obstacles: Set[Tuple[int, int]] = set()
        self.local_free: Set[Tuple[int, int]] = set()
        
        # OccupancyGrid metadata (world/map frame)
        self.grid_resolution = config.map_resolution
        self.grid_origin_x = config.map_origin_x
        self.grid_origin_y = config.map_origin_y
        self.grid_width = 0
        self.grid_height = 0
        
        # Inflated obstacles (local coords)
        self.inflated_obs: Set[Tuple[int, int]] = set()
        self.inflated_cost: Dict[Tuple[int, int],float] = {}
        self._inflation_offsets_cache: Dict[int, List[Tuple[int, int]]] = {}
        self._inflation_radius_cells: Optional[int] = None
        self._inflation_processed: Set[Tuple[int, int]] = set()
        self._last_grid_data: Optional[np.ndarray] = None
        
        # Version counters
        self.map_version: int = 0
        self.inflated_version: int = 0
        
        self.goal = (self.view_w // 2, self.view_h // 2)
        self.start = (0,0)

    # ---------- Coordinate conversions ----------
    
    def world_to_grid_cell(self, world_pos: Tuple[float, float]) -> Tuple[int, int]:
        """Convert world (map frame) coordinates to OccupancyGrid cell indices (global tile coords).

        Parameters:
        - world_pos: `(x, y)` in meters in the `map` frame.

        Returns:
        - `(gx, gy)` integer cell indices.
        """
        wx, wy = world_pos
        gx = int(math.floor((wx - self.grid_origin_x) / self.grid_resolution))
        gy = int(math.floor((wy - self.grid_origin_y) / self.grid_resolution))
        return gx, gy
    
    def grid_cell_to_world(self, grid_cell: Tuple[int, int]) -> Tuple[float, float]:
        """Convert OccupancyGrid cell indices (global) to world (map frame) coordinates (cell center).

        Parameters:
        - grid_cell: `(gx, gy)` integer cell indices.

        Returns:
        - `(x, y)` in meters in the `map` frame.
        """
        gx, gy = grid_cell
        wx = self.grid_origin_x + (gx + 0.5) * self.grid_resolution
        wy = self.grid_origin_y + (gy + 0.5) * self.grid_resolution
        return wx, wy
    
    def global_to_local(self, global_tile: Tuple[int, int]) -> Tuple[int, int]:
        """Convert global tile coords to local view coords.

        Parameters:
        - global_tile: `(gx, gy)`.

        Returns:
        - `(lx, ly)` local indices in the window.
        """
        gx, gy = global_tile
        ox, oy = self.view_origin_global
        return gx - ox, gy - oy
    
    def local_to_global(self, local_tile: Tuple[int, int]) -> Tuple[int, int]:
        """Convert local view coords to global tile coords.

        Parameters:
        - local_tile: `(lx, ly)`.

        Returns:
        - `(gx, gy)`.
        """
        lx, ly = local_tile
        ox, oy = self.view_origin_global
        return lx + ox, ly + oy
    
    def in_local_bounds(self, local_tile: Tuple[int, int]) -> bool:
        """Check if local tile is within the view window.

        Parameters:
        - local_tile: `(lx, ly)`.

        Returns:
        - `True` if inside; otherwise `False`.
        """
        x, y = local_tile
        return 0 <= x < self.view_w and 0 <= y < self.view_h

    def update_from_occupancy_grid(self, grid: OccupancyGrid, occ_threshold: int = 50) -> bool:
        """Update global map from OccupancyGrid message.

        Parameters:
        - grid: `nav_msgs/OccupancyGrid`.
        - occ_threshold: Values ≥ threshold → obstacle, `-1` → unknown, else free.
        Returns:
        - `True` when map contents changed and local view was rebuilt; otherwise `False`.
        """
        info = grid.info
        self.grid_resolution = float(info.resolution)
        self.grid_width = int(info.width)
        self.grid_height = int(info.height)
        self.grid_origin_x = float(info.origin.position.x)
        self.grid_origin_y = float(info.origin.position.y)

        # Treat each OccupancyGrid as a full snapshot
        # Parse grid data as int8
        data = np.array(grid.data, dtype=np.int8).reshape((self.grid_height, self.grid_width))

        # Skip expensive rebuild when map payload is unchanged
        if self._last_grid_data is not None and self._last_grid_data.shape == data.shape and np.array_equal(self._last_grid_data, data):
            return False

        self._last_grid_data = data.copy()

        self.global_obstacles.clear()
        self.global_free.clear()
        self.global_unknown.clear()
        
        # Update global obstacle sets
        # OccupancyGrid: row 0 = y=0 (bottom), cell (gx,gy) where (0,0) is lower-left
        for gy in range(self.grid_height):
            for gx in range(self.grid_width):
                val = data[gy, gx]
                global_tile = (gx, gy)
                
                if val >= occ_threshold:
                    self.global_obstacles.add(global_tile)
                    self.global_free.discard(global_tile)
                    self.global_unknown.discard(global_tile)
                elif val == -1:
                    self.global_unknown.add(global_tile)
                    self.global_obstacles.discard(global_tile)
                    self.global_free.discard(global_tile)
                else:  # Free
                    self.global_free.add(global_tile)
                    self.global_obstacles.discard(global_tile)
                    self.global_unknown.discard(global_tile)

            # Keep local window in sync even when view origin doesn't change
        
        self._rebuild_local_view()
        return True
    
    def update_view(self, robot_world_pos: Tuple[float, float]):
        """Update the local view window to center on the robot.

        Parameters:
        - robot_world_pos: `(x, y)` in meters.
        """
        # Convert robot world pos to grid cell (global tile)
        robot_global = self.world_to_grid_cell(robot_world_pos)
        
        # Center view on robot
        half_w = self.view_w // 2
        half_h = self.view_h // 2
        new_origin = (robot_global[0] - half_w, robot_global[1] - half_h)
        #print(new_origin)
        
        if new_origin != self.view_origin_global:
            self.view_origin_global = new_origin
            self._rebuild_local_view()
    
    def _rebuild_local_view(self):
        """Rebuild local obstacle/free sets from global map based on current view window."""
        ox, oy = self.view_origin_global
        
        self.local_obstacles.clear()
        self.local_free.clear()
        
        for ly in range(self.view_h):
            for lx in range(self.view_w):
                global_tile = (ox + lx, oy + ly)
                
                if global_tile in self.global_obstacles:
                    self.local_obstacles.add((lx, ly))
                elif global_tile in self.global_free:
                    self.local_free.add((lx, ly))
        
        # Invalidate inflation cache
        self._inflation_processed.clear()
        self.inflated_obs.clear()
        
        self.map_version += 1
            
    # ---------- Efficient obstacle inflation ----------
    def _get_inflation_offsets(self, radius_cells: int) -> List[Tuple[int, int]]:
        if radius_cells in self._inflation_offsets_cache:
            return self._inflation_offsets_cache[radius_cells]
        r = max(0, int(radius_cells))
        offsets: List[Tuple[int, int]] = []
        r2 = r * r
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                if dx == 0 and dy == 0:
                    continue  # keep inflated separate from real obstacles
                if dx*dx + dy*dy <= r2:
                    offsets.append((dx, dy))
        self._inflation_offsets_cache[radius_cells] = offsets
        return offsets

    def inflate_obstacles(self, radius_meters: float):
        """Inflate local_obstacles into inflated_obs (local coords) with efficient incremental update."""
        # Determine radius in cells
        radius_cells = int(math.ceil(max(0.0, float(radius_meters)) / max(1e-6, self.grid_resolution)))
        
        # Reset caches if radius changed
        if self._inflation_radius_cells != radius_cells:
            self._inflation_radius_cells = radius_cells
            self.inflated_obs.clear()
            self._inflation_processed.clear()
        
        offsets = self._get_inflation_offsets(radius_cells)
        
        changed = False
        # Detect removals
        removed = self._inflation_processed - self.local_obstacles
        if removed:
            self._inflation_processed -= removed
            self.inflated_obs.clear()
            self.inflated_cost.clear()
            for (ox, oy) in self._inflation_processed:
                for dx, dy in offsets:
                    x, y = ox + dx, oy + dy
                    if 0 <= x < self.view_w and 0 <= y < self.view_h and (x, y) not in self.local_obstacles:
                        self.inflated_obs.add((x, y))
                        self.inflated_cost[(x,y)] = 500/np.hypot(dx,dy)
            changed = True
        
        # Additions: process only new obstacles
        new_obs = self.local_obstacles - self._inflation_processed
        if not new_obs:
            if changed:
                self.inflated_version += 1
            return
        
        for (ox, oy) in new_obs:
            for dx, dy in offsets:
                x, y = ox + dx, oy + dy
                if 0 <= x < self.view_w and 0 <= y < self.view_h and (x, y) not in self.local_obstacles:
                    self.inflated_obs.add((x, y))
                    self.inflated_cost[(x,y)] = 500/np.hypot(dx,dy)
        
        self._inflation_processed |= new_obs
        self.inflated_version += 1

class Robot:
    def __init__(self, pos: Coord):
        """Robot posture container.

        Parameters:
        - pos: Initial `(x, y)` world position.
        """
        self.cont_pos: Tuple[float, float] = (float(pos[0]), float(pos[1]))
        self.heading: float = np.pi

    def update_posture(self, pos: Tuple[float, float], heading: float):
        """Update robot position and heading.

        Parameters:
        - pos: `(x, y)` world coordinates in meters.
        - heading: Yaw in radians.
        """
        self.cont_pos = pos
        self.heading = heading
    

class DStarROS(Node):
    def __init__(self):
        """ROS orchestrator for D* Lite local planning and path publishing.

        Subscribes:
        - `/map`: `nav_msgs/OccupancyGrid`
        - `/goal_posture`: `std_msgs/Float32MultiArray`

        Publishes:
        - `/local_view`: `path_planning/LocalView` (latched)
        - `/view_transform`: `std_msgs/Float32MultiArray` (latched)
        - `/path`: `std_msgs/Float32MultiArray`
        - `/path_local`: `std_msgs/Float32MultiArray`
        """
        super().__init__('dstar_ros_node')
        self.config = PlannerConfig.from_node(self)
        self.world = World(self.config)
        self.robot = Robot(self.world.start)
        # Set initial posture to (0,0,pi/2) in world coordinates
        self.robot.update_posture((0.0, 0.0), 0)
        self.planner = DStarLite(self.world.view_w, self.world.view_h, self.world.start, self.world.goal, blocked=())
        # Shared-state protection for concurrent callbacks
        self._lock = threading.RLock()
        self._goal_updated: bool = False
        self._planner_timer = None
        self._planner_period_s = 0.1
        self._prev_map_version = -1
        self._prev_inflated_version = -1
        self._old_path: List[Tuple[int, int]] = []
        self._shutting_down = False
        self._last_info_log_ns: Dict[str, int] = {}

        # Callback groups for ROS 2 executor scheduling
        self._io_cb_group = ReentrantCallbackGroup()
        self._planner_cb_group = MutuallyExclusiveCallbackGroup()

        # QoS profiles
        self._qos_default = QoSProfile(depth=1)
        self._qos_latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # ROS-related initializations
        # Subscribers/publishers (create after lock init to avoid callback races)
        self.map_sub = self.create_subscription(OccupancyGrid, "/map", self.map_callback, self._qos_default, callback_group=self._io_cb_group)
        self.goal_sub = self.create_subscription(Float32MultiArray, "/goal_posture", self.goal_callback, self._qos_default, callback_group=self._io_cb_group)
        # New LocalView publisher (replaces /local_map OccupancyGrid for UI)
        self.local_map_pub = self.create_publisher(OccupancyGrid, "/local_map", self._qos_default)
        self.local_view_pub = self.create_publisher(LocalView, "/local_view", self._qos_latched)
        self.view_transform_pub = self.create_publisher(Float32MultiArray, "/view_transform", self._qos_latched)
        # TF for map->base_footprint pose
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, node=self)
        # Publish both a smoothed world-coordinate path and a local-coordinate path
        self.path_pub_world = self.path_pub = self.create_publisher(Float32MultiArray, "/path", self._qos_default)
        self.path_pub_local = self.create_publisher(Float32MultiArray, "/path_local", self._qos_default)
        self.have_map = False

        # Obstacle inflation configuration
        self.inflation_radius_m = self.config.inflation_radius_m
        self.use_inflation = self.config.use_inflation
        self.blocked = set()
        
        self.goal_posture = (0.0,0.0,0.0) #x,y,theta
        self._planner_period_s = self.config.planner_period_s

    def _parse_goal_message(self, data: List[float]) -> Tuple[float, float, float]:
        """Parse goal message as either `[x, y, yaw]` or `[x0, y0, x1, y1]`.

        Falls back to current goal posture if input is malformed.
        """
        if len(data) >= 4:
            x0, y0, x1, y1 = map(float, data[:4])
            yaw = float(np.arctan2(y1 - y0, x1 - x0))
            return (x0, y0, yaw)
        if len(data) >= 3:
            x, y, yaw = map(float, data[:3])
            return (x, y, yaw)
        if len(data) >= 2:
            x, y = map(float, data[:2])
            return (x, y, float(self.goal_posture[2]))
        return tuple(self.goal_posture)

    def _log_info_throttled(self, key: str, message: str, period_s: float = 1.0) -> None:
        """Log info messages at most once per period per key."""
        now_ns = self.get_clock().now().nanoseconds
        period_ns = int(max(0.0, period_s) * 1e9)
        last_ns = self._last_info_log_ns.get(key, 0)
        if now_ns - last_ns >= period_ns:
            self.get_logger().info(message)
            self._last_info_log_ns[key] = now_ns

    def goal_callback(self, msg: Float32MultiArray):
        """Receive goal posture and set internal goal.

        Parameters:
        - msg: `[x, y, yaw]` or `[x0, y0, x1, y1]` as `Float32MultiArray`.
        """
        if self._shutting_down:
            return
        with self._lock:
            data = list(msg.data)
            self.goal_posture = self._parse_goal_message(data)
            self.world.goal = self.goal_posture[:2]
            self._goal_updated = True

    def publish_local_view(self):
        """Publish `/local_view` and `/view_transform` describing the current local window."""
        if self._shutting_down:
            return
        def _pack_pairs(points: Set[Tuple[int, int]], width: int, height: int) -> List[int]:
            packed: List[int] = []
            for lx, ly in points:
                if 0 <= lx < width and 0 <= ly < height:
                    packed.extend([int(lx), int(ly)])
            return packed

        # Publish a compact LocalView message describing the current local view window
        with self._lock:
            w = int(self.world.view_w)
            h = int(self.world.view_h)
            free_list = _pack_pairs(self.world.local_free, w, h)
            obs_list = _pack_pairs(self.world.local_obstacles, w, h)
            inflated_list = _pack_pairs(self.world.inflated_obs, w, h)
            self._log_info_throttled(
                "local_view_sizes",
                f"local_view sizes free={len(free_list)} obs={len(obs_list)} inflated={len(inflated_list)}",
                period_s=1.0,
            )
            lv = LocalView()
            lv.header.stamp = self.get_clock().now().to_msg()
            lv.header.frame_id = "map"
            lv.free = free_list
            lv.obstacles = obs_list
            lv.inflated = inflated_list
            lv.width = w
            lv.height = h

            # Also publish the view transform as before so UI can compute world origin and resolution
            res = float(self.world.grid_resolution)
            ox, oy = self.world.view_origin_global
            origin_x = self.world.grid_origin_x + ox * res
            origin_y = self.world.grid_origin_y + oy * res

        tr = Float32MultiArray()
        tr.data = [origin_x, origin_y, float(ox), float(oy), res]
        if rclpy.ok():
            self.local_view_pub.publish(lv)
            self.view_transform_pub.publish(tr)

    def map_callback(self, msg: OccupancyGrid):
        """Update world sets from `/map` occupancy grid and mark availability."""
        if self._shutting_down:
            return
        # Update world knowledge from occupancy grid
        with self._lock:
            changed = self.world.update_from_occupancy_grid(msg)
            self.have_map = True
        if changed:
            self._log_info_throttled("map_rx", "Received /map OccupancyGrid.", period_s=1.0)

    def _planner_tick(self):
        """Planner timer tick: TF update, view center, obstacle update, then plan/publish."""
        if self._shutting_down or not rclpy.ok():
            return

        # Proceed even if no map is available: treat missing map as empty (no obstacles).
        # This avoids blocking planner startup when a latched or delayed map isn't present.

        # Update robot posture from TF and center view
        with self._lock:
            self.update_robot_posture_tf()
            x, y = self.robot.cont_pos
            self.world.update_view((x, y))

            # Update start to robot's local position
            robot_global = self.world.world_to_grid_cell((x, y))
            robot_local = self.world.global_to_local(robot_global)
            if self.world.in_local_bounds(robot_local):
                self.world.start = robot_local

            # Update obstacles/inflation (don't publish unless something changed)
            self.update_obstacles()

            goal_flag = self._goal_updated
            if goal_flag:
                self._goal_updated = False

            # Detect whether the local view or inflation changed since last publish
            map_changed = (self.world.map_version != self._prev_map_version) or (self.use_inflation and self.world.inflated_version != self._prev_inflated_version)

            # Only publish the local view when something actually changed to avoid flooding the UI
            if map_changed:
                self.publish_local_view()

            self._prev_map_version = self.world.map_version
            self._prev_inflated_version = self.world.inflated_version

        # Run planner under lock to keep world/blocked consistent
        if goal_flag or map_changed:
            with self._lock:
                self._old_path = self.plan_full_path(self._old_path)
                self.publish_local_path(self._old_path)

    def start(self):
        """Start planner timer callback."""
        if self._planner_timer is None:
            self._planner_timer = self.create_timer(
                self._planner_period_s,
                self._planner_tick,
                callback_group=self._planner_cb_group,
            )
        elif self._planner_timer.is_canceled():
            self._planner_timer.reset()

    def stop(self):
        """Stop planner timer callback."""
        self._shutting_down = True
        if self._planner_timer is not None:
            self._planner_timer.cancel()
            self.destroy_timer(self._planner_timer)
            self._planner_timer = None
    

    def _tf_quat_to_yaw(self, q) -> float:
        """Convert quaternion to yaw (radians)."""
        # q: geometry_msgs/Quaternion
        # yaw from quaternion (assuming normalized)
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def set_start_goal(self, start: Tuple[int, int], goal: Tuple[float, float]):
        """Set local start tile and world goal coordinates."""
        self.world.start = start
        self.world.goal = goal
    
    def set_goal_posture(self,goal_points):
        """Compute goal yaw from two points and store `(x, y, yaw)`."""
        self.world.goal = goal_points[0]
        orientation = np.arctan2(goal_points[1][1]-goal_points[0][1],goal_points[1][0]-goal_points[0][0])
        #print(orientation)
        self.goal_posture = (self.world.goal[0],self.world.goal[1],orientation)

    def update_robot_posture(self, pos: Tuple[float, float], heading: float):
        """Directly update robot posture with provided position and yaw."""
        self.robot.update_posture(pos, heading)
    
    def update_robot_posture_tf(self):
        """Lookup TF `map`→`base_footprint` and update internal robot posture."""
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", Time(clock_type=self.get_clock().clock_type), Duration(seconds=0.05))
            x = tf.transform.translation.x
            y = tf.transform.translation.y
            yaw = self._tf_quat_to_yaw(tf.transform.rotation)
            self.update_robot_posture((x, y), yaw)
                    
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            #print('Frame not found.')
            pass


    def update_lidar_collisions(self, lidar_collisions: List[Tuple[int, int]]):
        """Deprecated; kept for compatibility (no-op when using OccupancyGrid)."""
        # Deprecated when using OccupancyGrid; kept for compatibility (no-op)
        return
    def update_obstacles(self):
        """Refresh `blocked` from local and inflated obstacles for planning."""
        if self.use_inflation:
            self.world.inflate_obstacles(self.inflation_radius_m)
        
        # Use local obstacles for planning
        blocked = set(self.world.local_obstacles)
        if self.use_inflation:
            blocked |= set(self.world.inflated_obs)
        self.blocked = blocked

    def plan_path(self):
        """Plan in the local view window using current obstacles; returns local tile path or `None`."""
        # Robot position in local coords
        robot_global = self.world.world_to_grid_cell(self.robot.cont_pos)
        robot_local = self.world.global_to_local(robot_global)
        
        # Goal should be in local coords
        goal_local = self.world.global_to_local(self.world.world_to_grid_cell(self.world.goal))
        
        # Check bounds
        if not (self.world.in_local_bounds(robot_local) and self.world.in_local_bounds(goal_local)):
            return None
        
        # Plan in local view window
        #self.planner = DStarLite(self.world.view_w, self.world.view_h, robot_local, goal_local, blocked=blocked)
        self.planner = DStarLite(self.world.view_w, self.world.view_h, robot_local, goal_local, blocked=self.blocked)
        
        self.planner.compute_shortest_path(step_budget=50000)
        path_local = self.planner.get_shortest_path(max_len=self.world.view_w * self.world.view_h)
        # Return path in local coords (for rendering)
        return path_local
    
    def check_robot_collisions(self, world_pos: Tuple[float, float], heading: float) -> bool:
        """Test robot footprint corners against blocked local tiles at given pose."""
        robot_width = self.config.robot_width
        robot_length = self.config.robot_length
        corners = [
            (robot_width / 2, 0),
            (-robot_width / 2, 0),
            (robot_width / 2, robot_length),
            (-robot_width / 2, robot_length),
        ]
        for corner in corners:
            corner_pos = [world_pos[0] - corner[0] * np.sin(heading) + corner[1] * np.cos(heading),world_pos[1] + corner[0] * np.cos(heading) + corner[1] * np.sin(heading)]
            corner_tile = self.world.global_to_local(self.world.world_to_grid_cell(corner_pos))
            #print(corner_tile)
            if corner_tile in self.blocked:
                return True
        return False

    def get_interpolated_path(self, path: List[Tuple[int, int]], num_points=700):
        """Simplify, convert, and smooth a local tile path to a world-frame path; returns `(2, N)` array or `None`."""
        if path is None:
            return None
        if len(path) < 4:
            return path
        # 1) Shortcut the tile path using line-of-sight to remove zigzags
        tile_path = self.simplify_path_tiles(path)
        #tile_path = path

        # Optional: remove strictly colinear intermediate points (grid artifacts)
        tile_path = self.remove_colinear_tiles(tile_path)

        # 2) Convert to world coordinates
        world_pts = [self.world.grid_cell_to_world(self.world.local_to_global(t)) for t in tile_path]
        # If the path is a straight segment (or collapses to start/end), return evenly sampled points
        if len(world_pts) <= 1:
            return None
        # 3) Smooth with centripetal Catmull–Rom to avoid overshoot
        smoothed = self.catmull_rom_chain(world_pts, total_samples=num_points, alpha=0.8,orientation_forcing=None)
        smoothed_arr = np.array(smoothed, dtype=np.float32)
        return smoothed_arr.T

    # ---------- Path smoothing helpers ----------
    def bresenham_line(self, x0: int, y0: int, x1: int, y1: int):
        """Yield integer points along a Bresenham line between two tiles."""
        dx = abs(x1 - x0)
        dy = -abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx + dy
        x, y = x0, y0
        while True:
            yield (x, y)
            if x == x1 and y == y1:
                break
            e2 = 2 * err
            if e2 >= dy:
                err += dy
                x += sx
            if e2 <= dx:
                err += dx
                y += sy

    def has_line_of_sight(self, a: Tuple[int, int], b: Tuple[int, int]) -> bool:
        """Return whether straight segment from `a` to `b` is free of obstacles."""
        # Check if straight segment from a to b crosses an obstacle tile
        for (x, y) in self.bresenham_line(a[0], a[1], b[0], b[1]):
            if not self.world.in_local_bounds((x, y)):
                return False
            if (x, y) in self.blocked:
                return False
        return True

    def simplify_path_tiles(self, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """Shortcut a path by merging segments with line-of-sight into single steps."""
        if not path:
            return []
        simplified = [path[0]]
        i = 0
        n = len(path)
        while i < n - 1:
            j = i + 1
            # Extend j as far as line of sight holds
            while j < n and self.has_line_of_sight(path[i], path[j]):
                j += 1
            # The last feasible is j-1
            simplified.append(path[j - 1])
            i = j - 1
        return simplified

    def remove_colinear_tiles(self, path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """Drop strictly colinear intermediate tiles to reduce redundancy."""
        if len(path) <= 2:
            return path
        out = [path[0]]
        for k in range(1, len(path) - 1):
            x0, y0 = path[k - 1]
            x1, y1 = path[k]
            x2, y2 = path[k + 1]
            v1 = (x1 - x0, y1 - y0)
            v2 = (x2 - x1, y2 - y1)
            # Cross product zero -> colinear in grid; also ensure same direction
            cross = v1[0] * v2[1] - v1[1] * v2[0]
            same_dir = (np.sign(v1[0]) == np.sign(v2[0]) or v1[0] == 0 or v2[0] == 0) and \
                       (np.sign(v1[1]) == np.sign(v2[1]) or v1[1] == 0 or v2[1] == 0)
            if not (cross == 0 and same_dir):
                out.append(path[k])
        out.append(path[-1])
        return out

    def catmull_rom_chain(self, pts: List[Tuple[float, float]], total_samples: int = 500, alpha: float = 0.5, orientation_forcing = None) -> List[Tuple[float, float]]:
        """Produce centripetal Catmull–Rom samples through `pts` with `total_samples` and `alpha`."""
        # Allocate samples proportional to segment lengths
        seg_lens = [np.hypot(pts[i+1][0]-pts[i][0], pts[i+1][1]-pts[i][1]) for i in range(len(pts)-1)]
        total_len = max(1e-6, float(sum(seg_lens)))
        samples_per_seg = [max(2, int(round(total_samples * (L / total_len)))) for L in seg_lens]
        # Ensure exact total by adjusting the last
        diff = total_samples - sum(samples_per_seg)
        if samples_per_seg:
            samples_per_seg[-1] += diff

        def tj(ti, pi, pj):
            dx = pj[0] - pi[0]
            dy = pj[1] - pi[1]
            return ti + (dx*dx + dy*dy) ** (alpha * 0.5)

        out: List[Tuple[float, float]] = []
        n = len(pts)
        for i in range(n-1):
            p0 = pts[i - 1] if i - 1 >= 0 else pts[i]
            p1 = pts[i]
            p2 = pts[i + 1]
            p3 = pts[i + 2] if i + 2 < n else pts[i+1] if orientation_forcing is None else orientation_forcing 

            t0 = 0.0
            t1 = tj(t0, p0, p1)
            t2 = tj(t1, p1, p2)
            t3 = tj(t2, p2, p3)

            m = samples_per_seg[i]
            # Avoid duplicating points between segments
            ts = np.linspace(t1, t2, m, endpoint=(i == n - 2))
            for t in ts:
                # A1, A2, A3
                A1 = ((t1 - t)/(t1 - t0) * np.array(p0) + (t - t0)/(t1 - t0) * np.array(p1)) if (t1 - t0) != 0 else np.array(p1)
                A2 = ((t2 - t)/(t2 - t1) * np.array(p1) + (t - t1)/(t2 - t1) * np.array(p2)) if (t2 - t1) != 0 else np.array(p2)
                A3 = ((t3 - t)/(t3 - t2) * np.array(p2) + (t - t2)/(t3 - t2) * np.array(p3)) if (t3 - t2) != 0 else np.array(p3)
                # B1, B2
                B1 = ((t2 - t)/(t2 - t0) * A1 + (t - t0)/(t2 - t0) * A2) if (t2 - t0) != 0 else A2
                B2 = ((t3 - t)/(t3 - t1) * A2 + (t - t1)/(t3 - t1) * A3) if (t3 - t1) != 0 else A3
                # C
                C = ((t2 - t)/(t2 - t1) * B1 + (t - t1)/(t2 - t1) * B2) if (t2 - t1) != 0 else B2
                out.append((float(C[0]), float(C[1])))
        return out
    
    def _publish_null_world_path(self) -> None:
        """Publish sentinel empty world path on `/path` for downstream consumers."""
        null_msg = Float32MultiArray()
        null_msg.layout.data_offset = 1
        if rclpy.ok():
            self.path_pub_world.publish(null_msg)

    def _world_points_from_local_path(self, path: List[Tuple[int, int]]) -> List[Tuple[float, float]]:
        """Convert local tile path to world points."""
        return [self.world.grid_cell_to_world(self.world.local_to_global(tile)) for tile in path]

    def _path_difference_error(self, old_path: List[Tuple[int, int]], new_path: List[Tuple[int, int]]) -> float:
        """Compute RMS world-coordinate difference between aligned tails of two paths."""
        old_path_world = self._world_points_from_local_path(old_path)
        new_path_world = self._world_points_from_local_path(new_path)
        compare_len = min(len(old_path_world), len(new_path_world))
        old_path_np = np.array(old_path_world[-compare_len:]).flatten()
        new_path_np = np.array(new_path_world[-compare_len:]).flatten()
        return float(np.sqrt(np.mean((new_path_np - old_path_np) ** 2)))

    def plan_full_path(self, old_path: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """Plan local path, check goal reachability, smooth world path, and publish; reuse if similar."""
        path_similarity_threshold = 0.8

        self._log_info_throttled("planning_start", "Planning full path...", period_s=1.0)
        self.update_obstacles()
        #print(self.goal_posture)

        if self.check_robot_collisions(self.goal_posture[:2],self.goal_posture[2]):
            self._publish_null_world_path()
            self.get_logger().warn("Goal state not reachable")
            return []

        path = self.plan_path()
        #print(path)

        if path is None or len(path) == 1:
            self._publish_null_world_path()
            self._log_info_throttled("path_none", "Path is none", period_s=1.0)
            return []

        if len(path) < 6:
            self._log_info_throttled("path_short", "Path length below smoothing threshold", period_s=1.0)
            return path

        if len(old_path) > 2:
            error = self._path_difference_error(old_path, path)
            self._log_info_throttled("path_diff", f"Path difference error: {error}", period_s=1.0)
            if abs(error) < path_similarity_threshold:
                self._log_info_throttled("path_similar", "Path is too similar", period_s=1.0)
                return path

        interpolated_path = self.get_interpolated_path(path)
        if interpolated_path is not None:
            # interpolated_path is a 2xN numpy array [x_row; y_row] in world coordinates
            publishable_world = self.convert_to_multi_array(interpolated_path)
            # Publish smoothed world coordinates
            # Also publish backwards-compatible /path
            if rclpy.ok():
                self.path_pub.publish(publishable_world)
        return path
    
    def publish_local_path(self,local_path):
        """Convert and publish local path on `/path_local`."""
        publishable_local = self.convert_local_to_ma(local_path)
        if rclpy.ok():
            self.path_pub_local.publish(publishable_local)
    

    def convert_to_multi_array(self,path):
        """Convert world-frame path matrix `(2, N)` into `Float32MultiArray` with appended yaw row."""
        ma = Float32MultiArray()
        ma.layout.data_offset = 0
        ma.layout.dim.append(MultiArrayDimension())
        ma.layout.dim[0].label = "height"
        ma.layout.dim[0].size = 3
        ma.layout.dim[0].stride = 2
        angles = np.zeros(len(path[0,:]),dtype=float)
        angles[-1] = self.goal_posture[2]
        path = np.vstack([path,angles])
        ma.data = path.flatten()
        return ma
    
    def convert_local_to_ma(self,local_path):
        """Convert local tile path into `Float32MultiArray` with `[xs..., ys...]`."""
        local_path_x = [point[0] for point in local_path]
        local_path_y = [point[1] for point in local_path]
        ma = Float32MultiArray()
        ma.layout.data_offset = 0
        ma.layout.dim.append(MultiArrayDimension())
        ma.layout.dim[0].label = "height"
        ma.layout.dim[0].size = 2
        ma.layout.dim[0].stride = 2
        ma.data = local_path_x + local_path_y
        return ma

def main(args=None):
    rclpy.init()
    dstar = DStarROS()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(dstar)
    # Start headless planner
    dstar.start()
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        dstar.stop()
        executor.remove_node(dstar)
        executor.shutdown(timeout_sec=2.0)
        dstar.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()

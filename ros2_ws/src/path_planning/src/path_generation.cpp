#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "path_planning/dstar_lite.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/multi_array_dimension.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "walker_interfaces/msg/local_view.hpp"

namespace
{

using path_planning::Coord;

struct PlannerConfig
{
  int local_view_tiles_w{200};
  int local_view_tiles_h{200};
  int window_width_px{800};
  int window_height_px{800};
  double map_resolution{0.2};
  double map_origin_x{0.0};
  double map_origin_y{0.0};
  double robot_width{0.71};
  double robot_length{0.78};
  double planner_period_s{0.1};
  double local_view_publish_interval{0.15};
  double inflation_radius_m{0.65};
  double safety_inflation_ratio{0.6};
  bool use_inflation{true};
  int view_recenter_deadband_cells{10};
  double goal_reached_radius_m{0.2};

  static PlannerConfig from_node(rclcpp::Node & node)
  {
    PlannerConfig cfg;
    node.declare_parameter("window_width_px", cfg.window_width_px);
    node.declare_parameter("window_height_px", cfg.window_height_px);
    node.declare_parameter("local_view_tiles_w", cfg.local_view_tiles_w);
    node.declare_parameter("local_view_tiles_h", cfg.local_view_tiles_h);
    node.declare_parameter("map_resolution", cfg.map_resolution);
    node.declare_parameter("map_origin_x", cfg.map_origin_x);
    node.declare_parameter("map_origin_y", cfg.map_origin_y);
    node.declare_parameter("robot_width", cfg.robot_width);
    node.declare_parameter("robot_length", cfg.robot_length);
    node.declare_parameter("planner_period_s", cfg.planner_period_s);
    node.declare_parameter("local_view_publish_interval", cfg.local_view_publish_interval);
    node.declare_parameter("inflation_radius_m", cfg.inflation_radius_m);
    node.declare_parameter("safety_inflation_ratio", cfg.safety_inflation_ratio);
    node.declare_parameter("use_inflation", cfg.use_inflation);
    node.declare_parameter("view_recenter_deadband_cells", cfg.view_recenter_deadband_cells);
    node.declare_parameter("goal_reached_radius_m", cfg.goal_reached_radius_m);

    node.get_parameter("window_width_px", cfg.window_width_px);
    node.get_parameter("window_height_px", cfg.window_height_px);
    node.get_parameter("local_view_tiles_w", cfg.local_view_tiles_w);
    node.get_parameter("local_view_tiles_h", cfg.local_view_tiles_h);
    node.get_parameter("map_resolution", cfg.map_resolution);
    node.get_parameter("map_origin_x", cfg.map_origin_x);
    node.get_parameter("map_origin_y", cfg.map_origin_y);
    node.get_parameter("robot_width", cfg.robot_width);
    node.get_parameter("robot_length", cfg.robot_length);
    node.get_parameter("planner_period_s", cfg.planner_period_s);
    node.get_parameter("local_view_publish_interval", cfg.local_view_publish_interval);
    node.get_parameter("inflation_radius_m", cfg.inflation_radius_m);
    node.get_parameter("safety_inflation_ratio", cfg.safety_inflation_ratio);
    node.get_parameter("use_inflation", cfg.use_inflation);
    node.get_parameter("view_recenter_deadband_cells", cfg.view_recenter_deadband_cells);
    node.get_parameter("goal_reached_radius_m", cfg.goal_reached_radius_m);
    return cfg;
  }
};

// Per-cell state of the local view window (dense row-major array)
enum LocalTile : uint8_t
{
  TILE_UNKNOWN = 0,
  TILE_FREE = 1,
  TILE_OBSTACLE = 2,
};

struct World
{
  explicit World(const PlannerConfig & config)
  : view_w(config.local_view_tiles_w),
    view_h(config.local_view_tiles_h),
    grid_resolution(config.map_resolution),
    grid_origin_x(config.map_origin_x),
    grid_origin_y(config.map_origin_y),
    goal_world{0.0, 0.0},
    start_local{0, 0}
  {
    goal_world = {static_cast<double>(view_w / 2), static_cast<double>(view_h / 2)};
    const std::size_t n = cell_count();
    local_state.assign(n, TILE_UNKNOWN);
    inflated_local.assign(n, 0);
  }

  int view_w;
  int view_h;

  Coord view_origin_global{0, 0};

  // Dense local-view state (index = ly * view_w + lx). Replaces the previous
  // per-cell hash sets: rebuilds are straight array writes and lookups are
  // O(1) with no hashing or allocation.
  std::vector<uint8_t> local_state;
  std::vector<uint8_t> inflated_local;  // 1 = within inflation radius of an obstacle

  // Raw snapshot of the latest /map payload (row-major grid_width×grid_height)
  std::vector<int8_t> map_data;

  double grid_resolution{0.2};
  double grid_origin_x{0.0};
  double grid_origin_y{0.0};
  int grid_width{0};
  int grid_height{0};
  int occ_threshold{50};

  std::unordered_map<int, std::vector<Coord>> inflation_offsets_cache;
  int inflation_radius_cells{-1};
  int inflated_for_map_version{-1};

  int map_version{0};
  int inflated_version{0};
  std::array<double, 2> goal_world;
  Coord start_local;

  std::size_t cell_count() const
  {
    return static_cast<std::size_t>(view_w) * static_cast<std::size_t>(view_h);
  }

  std::size_t lidx(const Coord & local_tile) const
  {
    return static_cast<std::size_t>(local_tile.second) * static_cast<std::size_t>(view_w) +
           static_cast<std::size_t>(local_tile.first);
  }

  Coord world_to_grid_cell(const std::array<double, 2> & world_pos) const
  {
    const int gx = static_cast<int>(std::floor((world_pos[0] - grid_origin_x) / grid_resolution));
    const int gy = static_cast<int>(std::floor((world_pos[1] - grid_origin_y) / grid_resolution));
    return {gx, gy};
  }

  std::array<double, 2> grid_cell_to_world(const Coord & grid_cell) const
  {
    return {
      grid_origin_x + (static_cast<double>(grid_cell.first) + 0.5) * grid_resolution,
      grid_origin_y + (static_cast<double>(grid_cell.second) + 0.5) * grid_resolution};
  }

  Coord global_to_local(const Coord & global_tile) const
  {
    return {global_tile.first - view_origin_global.first, global_tile.second - view_origin_global.second};
  }

  Coord local_to_global(const Coord & local_tile) const
  {
    return {local_tile.first + view_origin_global.first, local_tile.second + view_origin_global.second};
  }

  bool in_local_bounds(const Coord & local_tile) const
  {
    return local_tile.first >= 0 && local_tile.second >= 0 && local_tile.first < view_w &&
           local_tile.second < view_h;
  }

  bool update_from_occupancy_grid(const nav_msgs::msg::OccupancyGrid & grid)
  {
    const int new_width = static_cast<int>(grid.info.width);
    const int new_height = static_cast<int>(grid.info.height);
    const bool meta_changed =
      new_width != grid_width || new_height != grid_height ||
      grid.info.origin.position.x != grid_origin_x ||
      grid.info.origin.position.y != grid_origin_y ||
      static_cast<double>(grid.info.resolution) != grid_resolution;

    grid_resolution = static_cast<double>(grid.info.resolution);
    grid_width = new_width;
    grid_height = new_height;
    grid_origin_x = grid.info.origin.position.x;
    grid_origin_y = grid.info.origin.position.y;

    if (!meta_changed && map_data.size() == grid.data.size() &&
      std::equal(map_data.begin(), map_data.end(), grid.data.begin()))
    {
      return false;
    }

    // Keep only the raw payload; the local window is read directly from it,
    // so no global per-cell sets need rebuilding on every map update.
    map_data = grid.data;
    rebuild_local_view();
    return true;
  }

  void update_view(const std::array<double, 2> & robot_world_pos, int deadband_cells)
  {
    // Recenter only when the robot has drifted more than deadband_cells from
    // the window center. Recentering on every cell crossing (old behaviour)
    // forced a local-view rebuild AND a from-scratch D* Lite reconstruction
    // every 0.2 m of travel, defeating incremental replanning.
    const Coord robot_global = world_to_grid_cell(robot_world_pos);
    const Coord center{
      view_origin_global.first + view_w / 2, view_origin_global.second + view_h / 2};
    if (std::abs(robot_global.first - center.first) > deadband_cells ||
      std::abs(robot_global.second - center.second) > deadband_cells)
    {
      view_origin_global = {robot_global.first - view_w / 2, robot_global.second - view_h / 2};
      rebuild_local_view();
    }
  }

  const std::vector<Coord> & get_inflation_offsets(int radius_cells)
  {
    const auto it = inflation_offsets_cache.find(radius_cells);
    if (it != inflation_offsets_cache.end()) {
      return it->second;
    }

    std::vector<Coord> offsets;
    const int r = std::max(0, radius_cells);
    const int r2 = r * r;
    for (int dx = -r; dx <= r; ++dx) {
      for (int dy = -r; dy <= r; ++dy) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        if (dx * dx + dy * dy <= r2) {
          offsets.push_back({dx, dy});
        }
      }
    }

    return inflation_offsets_cache.emplace(radius_cells, std::move(offsets)).first->second;
  }

  void inflate_obstacles(double radius_meters)
  {
    const int radius_cells = static_cast<int>(
      std::ceil(std::max(0.0, radius_meters) / std::max(1e-6, grid_resolution)));

    // Dense full recompute, gated on the map version: with direct array
    // stamping this is cheap, and it only runs when the view actually changed.
    if (radius_cells == inflation_radius_cells && inflated_for_map_version == map_version) {
      return;
    }
    inflation_radius_cells = radius_cells;
    inflated_for_map_version = map_version;

    inflated_local.assign(cell_count(), 0);
    const std::vector<Coord> & offsets = get_inflation_offsets(radius_cells);
    for (int ly = 0; ly < view_h; ++ly) {
      for (int lx = 0; lx < view_w; ++lx) {
        if (local_state[lidx({lx, ly})] != TILE_OBSTACLE) {
          continue;
        }
        for (const auto & off : offsets) {
          const Coord p{lx + off.first, ly + off.second};
          if (in_local_bounds(p) && local_state[lidx(p)] != TILE_OBSTACLE) {
            inflated_local[lidx(p)] = 1;
          }
        }
      }
    }
    ++inflated_version;
  }

  void rebuild_local_view()
  {
    local_state.assign(cell_count(), TILE_UNKNOWN);

    const int ox = view_origin_global.first;
    const int oy = view_origin_global.second;
    for (int ly = 0; ly < view_h; ++ly) {
      const int gy = oy + ly;
      if (gy < 0 || gy >= grid_height) {
        continue;
      }
      for (int lx = 0; lx < view_w; ++lx) {
        const int gx = ox + lx;
        if (gx < 0 || gx >= grid_width) {
          continue;
        }
        const int8_t val = map_data[static_cast<std::size_t>(gy) * grid_width + gx];
        uint8_t state = TILE_FREE;
        if (val >= occ_threshold) {
          state = TILE_OBSTACLE;
        } else if (val == -1) {
          state = TILE_UNKNOWN;
        }
        local_state[lidx({lx, ly})] = state;
      }
    }

    ++map_version;
  }
};

struct Robot
{
  std::array<double, 2> cont_pos{0.0, 0.0};
  double heading{0.0};
};

class DStarROS : public rclcpp::Node
{
public:
  DStarROS()
  : Node("dstar_ros_node"),
    config_(PlannerConfig::from_node(*this)),
    world_(config_),
    tf_buffer_(this->get_clock())
  {
    io_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    planner_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::QoS qos_default(1);
    rclcpp::QoS qos_latched(1);
    qos_latched.reliable();
    qos_latched.transient_local();

    rclcpp::SubscriptionOptions io_opts;
    io_opts.callback_group = io_cb_group_;

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", qos_default,
      std::bind(&DStarROS::map_callback, this, std::placeholders::_1), io_opts);

    goal_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
      "/goal_posture", qos_default,
      std::bind(&DStarROS::goal_callback, this, std::placeholders::_1), io_opts);

    local_map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/local_map", qos_default);
    local_view_pub_ =
      this->create_publisher<walker_interfaces::msg::LocalView>("/local_view", qos_latched);
    view_transform_pub_ =
      this->create_publisher<std_msgs::msg::Float32MultiArray>("/view_transform", qos_latched);
    path_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/path", qos_default);
    path_pub_local_ =
      this->create_publisher<std_msgs::msg::Float32MultiArray>("/path_local", qos_default);

    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);

    robot_.cont_pos = {0.0, 0.0};
    robot_.heading = 0.0;

    planner_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(config_.planner_period_s),
      std::bind(&DStarROS::planner_tick, this), planner_cb_group_);
  }

private:
  std::array<double, 3> parse_goal_message(const std::vector<float> & data) const
  {
    if (data.size() >= 4) {
      const double x0 = static_cast<double>(data[0]);
      const double y0 = static_cast<double>(data[1]);
      const double x1 = static_cast<double>(data[2]);
      const double y1 = static_cast<double>(data[3]);
      return {x0, y0, std::atan2(y1 - y0, x1 - x0)};
    }
    if (data.size() >= 3) {
      return {
        static_cast<double>(data[0]),
        static_cast<double>(data[1]),
        static_cast<double>(data[2])};
    }
    if (data.size() >= 2) {
      return {
        static_cast<double>(data[0]),
        static_cast<double>(data[1]),
        goal_posture_[2]};
    }
    return goal_posture_;
  }

  void log_info_throttled(const std::string & key, const std::string & msg, double period_s = 1.0)
  {
    const auto now = this->now();
    const auto it = last_info_log_.find(key);
    if (it == last_info_log_.end() || (now - it->second).seconds() >= period_s) {
      RCLCPP_INFO(this->get_logger(), "%s", msg.c_str());
      last_info_log_[key] = now;
    }
  }

  void goal_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
  {
    std::scoped_lock<std::mutex> lk(lock_);
    goal_posture_ = parse_goal_message(msg->data);
    world_.goal_world = {goal_posture_[0], goal_posture_[1]};
    goal_updated_ = true;
  }

  void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    bool changed = false;
    {
      std::scoped_lock<std::mutex> lk(lock_);
      changed = world_.update_from_occupancy_grid(*msg);
      have_map_ = true;
    }
    if (changed) {
      log_info_throttled("map_rx", "Received /map OccupancyGrid", 1.0);
    }
  }

  void publish_local_view_locked()
  {
    walker_interfaces::msg::LocalView lv;
    lv.header.stamp = this->now();
    lv.header.frame_id = "map";
    lv.width = static_cast<int16_t>(world_.view_w);
    lv.height = static_cast<int16_t>(world_.view_h);

    for (int ly = 0; ly < world_.view_h; ++ly) {
      for (int lx = 0; lx < world_.view_w; ++lx) {
        const std::size_t i = world_.lidx({lx, ly});
        const auto x16 = static_cast<int16_t>(lx);
        const auto y16 = static_cast<int16_t>(ly);
        if (world_.local_state[i] == TILE_FREE) {
          lv.free.push_back(x16);
          lv.free.push_back(y16);
        } else if (world_.local_state[i] == TILE_OBSTACLE) {
          lv.obstacles.push_back(x16);
          lv.obstacles.push_back(y16);
        }
        if (world_.inflated_local[i] != 0) {
          lv.inflated.push_back(x16);
          lv.inflated.push_back(y16);
        }
        if (i < safety_blocked_.size() && safety_blocked_[i] != 0) {
          lv.safety_inflated.push_back(x16);
          lv.safety_inflated.push_back(y16);
        }
      }
    }

    const double res = world_.grid_resolution;
    const int ox = world_.view_origin_global.first;
    const int oy = world_.view_origin_global.second;
    const double origin_x = world_.grid_origin_x + static_cast<double>(ox) * res;
    const double origin_y = world_.grid_origin_y + static_cast<double>(oy) * res;

    std_msgs::msg::Float32MultiArray tr;
    tr.data = {
      static_cast<float>(origin_x), static_cast<float>(origin_y), static_cast<float>(ox),
      static_cast<float>(oy), static_cast<float>(res)};

    local_view_pub_->publish(lv);
    view_transform_pub_->publish(tr);
  }

  void planner_tick()
  {
    bool goal_flag = false;
    bool map_changed = false;
    {
      std::scoped_lock<std::mutex> lk(lock_);

      update_robot_posture_tf_locked();
      world_.update_view(robot_.cont_pos, config_.view_recenter_deadband_cells);

      const Coord robot_global = world_.world_to_grid_cell(robot_.cont_pos);
      const Coord robot_local = world_.global_to_local(robot_global);
      if (world_.in_local_bounds(robot_local)) {
        world_.start_local = robot_local;
      }

      update_obstacles_locked();

      goal_flag = goal_updated_;
      if (goal_flag) {
        goal_updated_ = false;
      }

      map_changed = (world_.map_version != prev_map_version_) ||
                    (config_.use_inflation && world_.inflated_version != prev_inflated_version_);

      if (map_changed) {
        publish_local_view_locked();
      }

      prev_map_version_ = world_.map_version;
      prev_inflated_version_ = world_.inflated_version;

      // Also replan when old_path_ is empty: this recovers the robot after an
      // inner-zone stop without waiting for a map or goal change to trigger it.
      if (goal_flag || map_changed || (have_map_ && old_path_.empty())) {
        old_path_ = plan_full_path_locked(old_path_);
        publish_local_path_locked(old_path_);
      }
    }
  }

  double quat_to_yaw(const geometry_msgs::msg::Quaternion & qmsg) const
  {
    tf2::Quaternion q(qmsg.x, qmsg.y, qmsg.z, qmsg.w);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    return yaw;
  }

  void update_robot_posture_tf_locked()
  {
    try {
      const geometry_msgs::msg::TransformStamped tf =
        tf_buffer_.lookupTransform("map", "base_footprint", tf2::TimePointZero);
      robot_.cont_pos = {tf.transform.translation.x, tf.transform.translation.y};
      robot_.heading = quat_to_yaw(tf.transform.rotation);
    } catch (const tf2::TransformException &) {
    }
  }

  void update_obstacles_locked()
  {
    if (config_.use_inflation) {
      world_.inflate_obstacles(config_.inflation_radius_m);
    }

    // Rebuild only when the underlying view or inflation actually changed.
    // (plan_full_path_locked temporarily opens/restores the robot's cell in
    // blocked_, but always leaves it back in the rebuilt state, so skipping
    // the rebuild is safe.)
    if (obstacles_for_map_version_ == world_.map_version &&
      obstacles_for_inflated_version_ == world_.inflated_version &&
      blocked_.size() == world_.cell_count())
    {
      return;
    }
    obstacles_for_map_version_ = world_.map_version;
    obstacles_for_inflated_version_ = world_.inflated_version;

    const std::size_t n = world_.cell_count();

    // Outer blocked set — used by D* Lite for path planning.  The path is
    // routed to stay outside the full inflation radius so there is headroom
    // for the robot's tracking error.
    blocked_.assign(n, 0);
    for (std::size_t i = 0; i < n; ++i) {
      if (world_.local_state[i] == TILE_OBSTACLE ||
        (config_.use_inflation && world_.inflated_local[i] != 0))
      {
        blocked_[i] = 1;
      }
    }

    // Inner (safety) blocked set — used only to decide whether to stop the
    // robot.  It is built at safety_inflation_ratio × inflation_radius_m.
    // The gap between the two zones lets the robot keep moving when it
    // drifts slightly into the outer planning margin without triggering an
    // emergency stop.
    safety_blocked_.assign(n, 0);
    for (std::size_t i = 0; i < n; ++i) {
      if (world_.local_state[i] == TILE_OBSTACLE) {
        safety_blocked_[i] = 1;
      }
    }
    if (config_.use_inflation) {
      const double inner_r =
        config_.inflation_radius_m * std::max(0.0, std::min(1.0, config_.safety_inflation_ratio));
      const int inner_cells = static_cast<int>(
        std::ceil(std::max(0.0, inner_r) / std::max(1e-6, world_.grid_resolution)));
      const std::vector<Coord> & inner_offsets = world_.get_inflation_offsets(inner_cells);
      for (int ly = 0; ly < world_.view_h; ++ly) {
        for (int lx = 0; lx < world_.view_w; ++lx) {
          if (world_.local_state[world_.lidx({lx, ly})] != TILE_OBSTACLE) {
            continue;
          }
          for (const auto & off : inner_offsets) {
            const Coord p{lx + off.first, ly + off.second};
            if (world_.in_local_bounds(p) &&
              world_.local_state[world_.lidx(p)] != TILE_OBSTACLE)
            {
              safety_blocked_[world_.lidx(p)] = 1;
            }
          }
        }
      }
    }
  }

  bool check_robot_collisions_locked(const std::array<double, 2> & world_pos, double heading) const
  {
    const std::array<std::array<double, 2>, 4> corners{{
      {config_.robot_width / 2.0, 0.0},
      {-config_.robot_width / 2.0, 0.0},
      {config_.robot_width / 2.0, config_.robot_length},
      {-config_.robot_width / 2.0, config_.robot_length},
    }};

    for (const auto & corner : corners) {
      const double x =
        world_pos[0] - corner[0] * std::sin(heading) + corner[1] * std::cos(heading);
      const double y =
        world_pos[1] + corner[0] * std::cos(heading) + corner[1] * std::sin(heading);
      const Coord local_tile = world_.global_to_local(world_.world_to_grid_cell({x, y}));
      if (world_.in_local_bounds(local_tile) && blocked_[world_.lidx(local_tile)] != 0) {
        return true;
      }
    }
    return false;
  }

  std::vector<Coord> plan_path_locked()
  {
    const Coord robot_global = world_.world_to_grid_cell(robot_.cont_pos);
    const Coord robot_local = world_.global_to_local(robot_global);
    const Coord goal_global = world_.world_to_grid_cell(world_.goal_world);
    const Coord goal_local = world_.global_to_local(goal_global);

    if (!world_.in_local_bounds(robot_local) || !world_.in_local_bounds(goal_local)) {
      planner_.reset();
      return {};
    }

    // Rebuild from scratch when the local view has shifted (all local coords are
    // now invalid) or the goal has moved.  Otherwise update incrementally.
    const bool view_shifted = (world_.view_origin_global != prev_view_origin_global_);
    const bool goal_changed = (goal_local != prev_goal_local_);

    if (!planner_ || view_shifted || goal_changed || prev_blocked_.size() != blocked_.size()) {
      planner_ = std::make_unique<path_planning::DStarLite>(
        world_.view_w, world_.view_h, robot_local, goal_local, blocked_);
      prev_blocked_ = blocked_;
      prev_view_origin_global_ = world_.view_origin_global;
      prev_goal_local_ = goal_local;
    } else {
      // Move start first so km_ is updated before edge changes propagate
      planner_->move_start(robot_local);

      // Apply only the diff since last tick — O(changed cells) instead of O(grid)
      for (std::size_t i = 0; i < blocked_.size(); ++i) {
        if (blocked_[i] != prev_blocked_[i]) {
          const Coord c{static_cast<int>(i % world_.view_w), static_cast<int>(i / world_.view_w)};
          planner_->update_obstacle(c, blocked_[i] != 0);
        }
      }
      prev_blocked_ = blocked_;
    }

    planner_->compute_shortest_path(50000);
    return planner_->get_shortest_path(static_cast<std::size_t>(world_.view_w * world_.view_h));
  }

  std::vector<Coord> bresenham_line(const Coord & a, const Coord & b) const
  {
    std::vector<Coord> pts;
    int x0 = a.first;
    int y0 = a.second;
    const int x1 = b.first;
    const int y1 = b.second;

    const int dx = std::abs(x1 - x0);
    const int sx = x0 < x1 ? 1 : -1;
    const int dy = -std::abs(y1 - y0);
    const int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    while (true) {
      pts.push_back({x0, y0});
      if (x0 == x1 && y0 == y1) {
        break;
      }
      const int e2 = 2 * err;
      if (e2 >= dy) {
        err += dy;
        x0 += sx;
      }
      if (e2 <= dx) {
        err += dx;
        y0 += sy;
      }
    }
    return pts;
  }

  bool has_line_of_sight(const Coord & a, const Coord & b) const
  {
    const auto line = bresenham_line(a, b);
    for (std::size_t i = 0; i < line.size(); ++i) {
      const auto & p = line[i];
      if (!world_.in_local_bounds(p) || blocked_[world_.lidx(p)] != 0) {
        return false;
      }
      // When Bresenham advances diagonally (both x and y step in one iteration)
      // the continuous line clips the corners of the two flanking cells.
      // D* Lite's edge_cost already forbids diagonal moves when these flanking
      // cells are blocked; apply the same rule here so simplify_path_tiles
      // cannot create segments that cut corners the planner itself would avoid.
      if (i + 1 < line.size()) {
        const auto & q = line[i + 1];
        const int sdx = q.first - p.first;
        const int sdy = q.second - p.second;
        if (sdx != 0 && sdy != 0) {
          const Coord flank_a{p.first + sdx, p.second};
          const Coord flank_b{p.first, p.second + sdy};
          if (!world_.in_local_bounds(flank_a) || blocked_[world_.lidx(flank_a)] != 0) {
            return false;
          }
          if (!world_.in_local_bounds(flank_b) || blocked_[world_.lidx(flank_b)] != 0) {
            return false;
          }
        }
      }
    }
    return true;
  }

  std::vector<Coord> simplify_path_tiles(const std::vector<Coord> & path) const
  {
    if (path.empty()) {
      return {};
    }

    std::vector<Coord> simplified;
    simplified.push_back(path.front());

    std::size_t i = 0;
    while (i + 1 < path.size()) {
      std::size_t j = i + 1;
      while (j < path.size() && has_line_of_sight(path[i], path[j])) {
        ++j;
      }
      simplified.push_back(path[j - 1]);
      i = j - 1;
    }
    return simplified;
  }

  std::vector<Coord> remove_colinear_tiles(const std::vector<Coord> & path) const
  {
    if (path.size() <= 2) {
      return path;
    }

    std::vector<Coord> out;
    out.push_back(path.front());
    for (std::size_t k = 1; k + 1 < path.size(); ++k) {
      const auto & p0 = path[k - 1];
      const auto & p1 = path[k];
      const auto & p2 = path[k + 1];
      const int v1x = p1.first - p0.first;
      const int v1y = p1.second - p0.second;
      const int v2x = p2.first - p1.first;
      const int v2y = p2.second - p1.second;
      const int cross = v1x * v2y - v1y * v2x;
      const bool same_dir =
        ((v1x == 0 || v2x == 0) || (v1x > 0) == (v2x > 0)) &&
        ((v1y == 0 || v2y == 0) || (v1y > 0) == (v2y > 0));
      if (!(cross == 0 && same_dir)) {
        out.push_back(path[k]);
      }
    }
    out.push_back(path.back());
    return out;
  }

  std::vector<std::array<double, 2>> get_world_path_points(const std::vector<Coord> & local_path) const
  {
    std::vector<std::array<double, 2>> world_pts;
    world_pts.reserve(local_path.size());
    for (const auto & t : local_path) {
      world_pts.push_back(world_.grid_cell_to_world(world_.local_to_global(t)));
    }
    return world_pts;
  }

  float path_difference_error(
    const std::vector<Coord> & old_path,
    const std::vector<Coord> & new_path) const
  {
    const auto old_world = get_world_path_points(old_path);
    const auto new_world = get_world_path_points(new_path);
    const std::size_t n = std::min(old_world.size(), new_world.size());
    if (n == 0) {
      return std::numeric_limits<float>::infinity();
    }

    double mse = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      const auto & a = old_world[old_world.size() - n + i];
      const auto & b = new_world[new_world.size() - n + i];
      const double dx = a[0] - b[0];
      const double dy = a[1] - b[1];
      mse += dx * dx + dy * dy;
    }
    mse /= static_cast<double>(2 * n);
    return static_cast<float>(std::sqrt(mse));
  }

  std_msgs::msg::Float32MultiArray convert_world_to_multi_array(
    const std::vector<std::array<double, 2>> & world_path) const
  {
    std_msgs::msg::Float32MultiArray ma;
    std_msgs::msg::MultiArrayDimension dim;
    dim.label = "height";
    dim.size = 3;
    dim.stride = 2;
    ma.layout.dim.push_back(dim);
    ma.layout.data_offset = 0;

    ma.data.reserve(world_path.size() * 3);
    for (const auto & p : world_path) {
      ma.data.push_back(static_cast<float>(p[0]));
    }
    for (const auto & p : world_path) {
      ma.data.push_back(static_cast<float>(p[1]));
    }
    for (std::size_t i = 0; i < world_path.size(); ++i) {
      ma.data.push_back(static_cast<float>(i + 1 == world_path.size() ? goal_posture_[2] : 0.0));
    }
    return ma;
  }

  std_msgs::msg::Float32MultiArray convert_local_to_multi_array(const std::vector<Coord> & local_path) const
  {
    std_msgs::msg::Float32MultiArray ma;
    std_msgs::msg::MultiArrayDimension dim;
    dim.label = "height";
    dim.size = 2;
    dim.stride = 2;
    ma.layout.dim.push_back(dim);
    ma.layout.data_offset = 0;

    ma.data.reserve(local_path.size() * 2);
    for (const auto & p : local_path) {
      ma.data.push_back(static_cast<float>(p.first));
    }
    for (const auto & p : local_path) {
      ma.data.push_back(static_cast<float>(p.second));
    }
    return ma;
  }

  void publish_null_world_path_locked()
  {
    // The empty-path replan retry runs every tick, so without this dedupe a
    // goalless (or reached-goal) planner re-publishes the null path at 10 Hz,
    // making the trajectory generator and controller reprocess a fresh
    // single-pose path every 100 ms ("New Path Received" log spam).
    if (last_published_null_) {
      return;
    }
    last_published_null_ = true;
    std_msgs::msg::Float32MultiArray null_msg;
    null_msg.layout.data_offset = 1;
    path_pub_->publish(null_msg);
  }

  std::vector<Coord> plan_full_path_locked(const std::vector<Coord> & old_path)
  {
    // RMS world-frame divergence (metres) between the aligned tails of the
    // old and new plans above which the smoothed /path is re-published.
    // Must stay small: /path_local (UI) updates every replan, but the
    // trajectory generator/controller only see changes published on /path,
    // so a large threshold leaves the robot following a stale path after
    // obstacle-driven replans.
    constexpr float path_similarity_threshold = 0.8F;
    update_obstacles_locked();

    // Goal hold: once the robot is within goal_reached_radius_m of the goal,
    // stop generating new paths.  Without this, every localisation jitter
    // (SLAM scan-match corrections on the real robot) produces a fresh 2-3
    // cell path, and the controller endlessly hunts around the goal point.
    // The controller still finishes its CURRENT path to its own (tighter)
    // goal_tolerance — only new plans are suppressed, not the active one.
    const double goal_dist = std::hypot(
      robot_.cont_pos[0] - goal_posture_[0], robot_.cont_pos[1] - goal_posture_[1]);
    if (goal_dist < config_.goal_reached_radius_m) {
      log_info_throttled("goal_hold", "Within goal radius — holding position", 2.0);
      return old_path;
    }

    if (check_robot_collisions_locked({goal_posture_[0], goal_posture_[1]}, goal_posture_[2])) {
      publish_null_world_path_locked();
      RCLCPP_WARN(this->get_logger(), "Goal state not reachable");
      return {};
    }

    // Two-zone inflation handling ─────────────────────────────────────────
    // The path planner uses the outer (full) inflation radius so the planned
    // route has generous clearance.  The robot is only forced to stop when it
    // enters the inner safety zone (safety_inflation_ratio × outer radius,
    // default 80 %).  In the gap between the two zones the robot is allowed to
    // keep moving: we temporarily open its grid cell so that D* Lite and the
    // line-of-sight simplifier can plan an escape route through it.
    //
    // After planning we restore the cell to both blocked_ and prev_blocked_ and
    // re-mark it in the live planner so that the next tick's incremental diff
    // stays consistent (otherwise D* Lite's internal state diverges).
    const Coord robot_global = world_.world_to_grid_cell(robot_.cont_pos);
    const Coord robot_local = world_.global_to_local(robot_global);
    bool robot_in_outer = false;

    if (world_.in_local_bounds(robot_local) && blocked_.size() == world_.cell_count()) {
      const std::size_t ri = world_.lidx(robot_local);
      if (safety_blocked_[ri] != 0) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Robot inside inner safety inflation zone — stopping");
        publish_null_world_path_locked();
        return {};
      }
      robot_in_outer = (blocked_[ri] != 0);
      if (robot_in_outer) {
        blocked_[ri] = 0;
        // update_obstacles_locked() above already marked this cell blocked in
        // D* Lite; explicitly open it now so plan_path_locked() can route from
        // the robot's current position regardless of incremental-diff timing.
        if (planner_) {
          planner_->update_obstacle(robot_local, false);
        }
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Robot in outer inflation gap — planning escape route");
      }
    }

    // Helper: restore robot_local to blocked_, prev_blocked_, and the live
    // planner after planning/simplification are complete.
    auto restore_robot_cell = [&]() {
      if (robot_in_outer) {
        const std::size_t ri = world_.lidx(robot_local);
        blocked_[ri] = 1;
        if (ri < prev_blocked_.size()) {
          prev_blocked_[ri] = 1;  // keep diff consistent next tick
        }
        if (planner_) {
          planner_->update_obstacle(robot_local, true);
        }
      }
    };
    // ─────────────────────────────────────────────────────────────────────

    std::vector<Coord> path = plan_path_locked();
    if (path.size() <= 1) {
      restore_robot_cell();
      if (robot_in_outer && !old_path.empty()) {
        // Robot is in the outer (planning) zone due to tracking error.
        // D* Lite cannot route from here, but the last valid path was planned
        // through free space and will naturally guide the robot back out.
        // Hold it rather than issuing a null stop.
        log_info_throttled("path_outer_hold", "Outer-zone replan failed — holding last path", 2.0);
        return old_path;
      }
      publish_null_world_path_locked();
      log_info_throttled("path_none", "Path is none", 1.0);
      return {};
    }

    if (path.size() >= 6 && old_path.size() > 2) {
      const float err = path_difference_error(old_path, path);
      if (std::abs(err) < path_similarity_threshold) {
        restore_robot_cell();
        return path;
      }
    }

    // simplify_path_tiles uses blocked_ for LoS checks; robot_local is still
    // open here so the LoS test from the robot's (outer-zone) position works.
    path = remove_colinear_tiles(simplify_path_tiles(path));
    restore_robot_cell();

    const auto world_path = get_world_path_points(path);
    path_pub_->publish(convert_world_to_multi_array(world_path));
    last_published_null_ = false;
    return path;
  }

  void publish_local_path_locked(const std::vector<Coord> & local_path)
  {
    path_pub_local_->publish(convert_local_to_multi_array(local_path));
  }

  PlannerConfig config_;
  World world_;
  Robot robot_;

  std::mutex lock_;
  std::atomic<bool> goal_updated_{false};

  rclcpp::CallbackGroup::SharedPtr io_cb_group_;
  rclcpp::CallbackGroup::SharedPtr planner_cb_group_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr goal_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr local_map_pub_;
  rclcpp::Publisher<walker_interfaces::msg::LocalView>::SharedPtr local_view_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr view_transform_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr path_pub_local_;
  rclcpp::TimerBase::SharedPtr planner_timer_;

  tf2_ros::Buffer tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  bool have_map_{false};
  int prev_map_version_{-1};
  int prev_inflated_version_{-1};
  std::array<double, 3> goal_posture_{0.0, 0.0, 0.0};

  // Dense row-major occupancy of the local view (index = ly * view_w + lx)
  std::vector<uint8_t> blocked_;
  std::vector<uint8_t> safety_blocked_;
  int obstacles_for_map_version_{-1};
  int obstacles_for_inflated_version_{-1};
  bool last_published_null_{false};
  std::vector<Coord> old_path_;
  std::unordered_map<std::string, rclcpp::Time> last_info_log_;

  // Persistent D* Lite state (Fix 6: incremental replanning)
  std::unique_ptr<path_planning::DStarLite> planner_;
  std::vector<uint8_t> prev_blocked_;
  Coord prev_view_origin_global_{std::numeric_limits<int>::min(), std::numeric_limits<int>::min()};
  Coord prev_goal_local_{-1, -1};
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DStarROS>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(node);
  exec.spin();
  exec.remove_node(node);
  rclcpp::shutdown();
  return 0;
}

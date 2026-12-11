/**
 * ui_node.cpp — C++ path-planning UI node
 *
 * Equivalent to UI.py but without Python's GIL, so ROS2 callbacks and Qt
 * rendering run with true parallelism via std::mutex (no GIL contention).
 *
 * Architecture:
 *   - UINode  : rclcpp::Node  — owns all ROS subscriptions/publications and
 *               shared state protected by a std::mutex.
 *   - UIWidget: QWidget       — owns all Qt rendering; reads a WorldSnapshot
 *               captured atomically from UINode, so view-transform updates
 *               never cause mid-frame coordinate inconsistencies.
 *   - main()  : spins the ROS executor on a background std::thread while Qt
 *               owns the main thread (required by most display servers).
 *
 * Map rebuild pipeline (same as Python version):
 *   _tick() detects a new map_version → spawns std::thread _rebuild_worker()
 *   → fills a QImage pixel-by-pixel (C++ speed, no numpy needed)
 *   → stores result in pending_map_ → paintEvent() converts to QPixmap on
 *   the main thread (QPixmap is not thread-safe; QImage is).
 *
 * Topics (identical to Python node):
 *   Sub: /path_local        (std_msgs/Float32MultiArray)
 *   Sub: /local_view        (walker_interfaces/LocalView)
 *   Sub: /view_transform    (std_msgs/Float32MultiArray)
 *   Pub: /goal_posture      (std_msgs/Float32MultiArray)
 *   TF:  map → base_footprint
 */

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <walker_interfaces/msg/local_view.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <QApplication>
#include <QWidget>
#include <QPainter>
#include <QTimer>
#include <QImage>
#include <QPixmap>
#include <QMouseEvent>
#include <QCloseEvent>
#include <QPolygon>
#include <QPushButton>
#include <QColor>
#include <QPen>
#include <QPoint>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <unordered_set>
#include <vector>

// ─── Tile coordinate helpers ─────────────────────────────────────────────────

using TileCoord = std::pair<int, int>;

struct TileHash {
    std::size_t operator()(const TileCoord& p) const noexcept {
        return std::hash<std::int64_t>{}(
            (static_cast<std::int64_t>(p.first) << 32) |
            static_cast<std::uint32_t>(p.second));
    }
};

using TileSet = std::unordered_set<TileCoord, TileHash>;

// ─── WorldSnapshot ───────────────────────────────────────────────────────────

/**
 * Immutable snapshot of all geometry fields needed for rendering.
 * Captured under the node mutex in one atomic read; all subsequent
 * coordinate calculations use local copies, eliminating race conditions
 * between view-transform callbacks and the render loop.
 */
struct WorldSnapshot {
    int view_h{0}, view_w{0};
    int origin_x{0}, origin_y{0};      // view_origin_global
    double grid_res{0.2};
    double grid_ox{0.0}, grid_oy{0.0};
    int win_w{800}, win_h{800};

    double tile_size_px() const {
        double tw = win_w / std::max(1, view_w);
        double th = win_h / std::max(1, view_h);
        return std::max(1.0, std::min(tw, th));
    }

    std::pair<double, double> padding() const {
        double t = tile_size_px();
        return {std::max(0.0, (win_w - view_w * t) * 0.5),
                std::max(0.0, (win_h - view_h * t) * 0.5)};
    }

    std::pair<double, double> local_to_pixel(int lx, int ly) const {
        double t = tile_size_px();
        auto [px, py] = padding();
        return {-ly * t + view_w * t + px, -lx * t + view_h * t + py};
    }

    // Continuous (sub-tile) variants: markers rendered with these glide
    // instead of hopping one grid cell at a time.
    std::pair<double, double> local_to_pixel_f(double lx, double ly) const {
        double t = tile_size_px();
        auto [px, py] = padding();
        return {-ly * t + view_w * t + px, -lx * t + view_h * t + py};
    }

    std::pair<double, double> world_to_pixel_f(double wx, double wy) const {
        double lx = (wx - grid_ox) / grid_res - origin_x;
        double ly = (wy - grid_oy) / grid_res - origin_y;
        return local_to_pixel_f(lx, ly);
    }

    std::pair<double, double> world_to_pixel(double wx, double wy) const {
        int gx = static_cast<int>(std::floor((wx - grid_ox) / grid_res));
        int gy = static_cast<int>(std::floor((wy - grid_oy) / grid_res));
        return local_to_pixel(gx - origin_x, gy - origin_y);
    }

    std::pair<int, int> world_to_local(double wx, double wy) const {
        int gx = static_cast<int>(std::floor((wx - grid_ox) / grid_res));
        int gy = static_cast<int>(std::floor((wy - grid_oy) / grid_res));
        return {gx - origin_x, gy - origin_y};
    }

    std::pair<int, int> pixel_to_local(double xp, double yp) const {
        double t = tile_size_px();
        auto [px, py] = padding();
        return {static_cast<int>(view_h - (yp - py) / t),
                static_cast<int>(view_w - (xp - px) / t)};
    }

    bool in_bounds(int lx, int ly) const {
        return lx >= 0 && lx < view_w && ly >= 0 && ly < view_h;
    }

    std::pair<double, double> local_to_world_center(int lx, int ly) const {
        int gx = lx + origin_x, gy = ly + origin_y;
        return {grid_ox + (gx + 0.5) * grid_res,
                grid_oy + (gy + 0.5) * grid_res};
    }
};

// ─── Shared state ─────────────────────────────────────────────────────────────

struct MapState {
    TileSet local_free;
    TileSet local_obs;
    TileSet inflated;
    TileSet safety_inflated;
    int version{0};
    int view_w{0}, view_h{0};
};

struct RobotState {
    double x{0.0}, y{0.0}, yaw{0.0};
};

// ─── UINode ──────────────────────────────────────────────────────────────────

class UINode : public rclcpp::Node {
public:
    // Shared state — always access under mutex_.
    std::mutex mutex_;
    MapState   map_;
    WorldSnapshot world_snap_;
    std::vector<TileCoord> path_local_;
    RobotState robot_;
    std::array<double, 3> goal_posture_{0.0, 0.0, 0.0};  // x, y, theta
    bool have_map_{false};
    bool use_inflation_{true};

    explicit UINode() : Node("ui_node_cpp") {
        declare_parameter("window_width_px",     800);
        declare_parameter("window_height_px",    800);
        declare_parameter("local_view_tiles_w",  200);
        declare_parameter("local_view_tiles_h",  200);
        declare_parameter("ui_fps",             30.0);
        declare_parameter("map_resolution",      0.2);
        declare_parameter("map_origin_x",        0.0);
        declare_parameter("map_origin_y",        0.0);
        declare_parameter("robot_width",         0.71);
        declare_parameter("robot_length",        0.78);
        declare_parameter("use_inflation",       true);

        win_w_      = get_parameter("window_width_px").as_int();
        win_h_      = get_parameter("window_height_px").as_int();
        tiles_w_    = get_parameter("local_view_tiles_w").as_int();
        tiles_h_    = get_parameter("local_view_tiles_h").as_int();
        fps_        = get_parameter("ui_fps").as_double();
        robot_w_    = get_parameter("robot_width").as_double();
        robot_l_    = get_parameter("robot_length").as_double();
        use_inflation_ = get_parameter("use_inflation").as_bool();

        world_snap_.win_w   = win_w_;
        world_snap_.win_h   = win_h_;
        world_snap_.view_w  = tiles_w_;
        world_snap_.view_h  = tiles_h_;
        world_snap_.grid_res = get_parameter("map_resolution").as_double();
        world_snap_.grid_ox  = get_parameter("map_origin_x").as_double();
        world_snap_.grid_oy  = get_parameter("map_origin_y").as_double();

        auto qos_default = rclcpp::QoS(1);
        auto qos_latched = rclcpp::QoS(rclcpp::KeepLast(1))
            .reliable().transient_local();

        path_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
            "/path_local", qos_default,
            [this](const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
                path_callback(msg);
            });

        view_sub_ = create_subscription<walker_interfaces::msg::LocalView>(
            "/local_view", qos_latched,
            [this](const walker_interfaces::msg::LocalView::SharedPtr msg) {
                local_view_callback(msg);
            });

        transform_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
            "/view_transform", qos_latched,
            [this](const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
                view_transform_callback(msg);
            });

        goal_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(
            "/goal_posture", qos_default);

        // Motor enable/disable for the ESP32 motor firmware, which subscribes
        // to "shutdown" (std_msgs/Bool): true = motors off.  Latched so the
        // last state survives a micro-ROS agent reconnect.
        motor_shutdown_pub_ = create_publisher<std_msgs::msg::Bool>(
            "/shutdown", qos_latched);

        tf_buffer_   = std::make_shared<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this);
    }

    int win_w() const { return win_w_; }
    int win_h() const { return win_h_; }
    double fps() const { return fps_; }
    double robot_width() const { return robot_w_; }
    double robot_length() const { return robot_l_; }

    void update_tf() {
        try {
            auto tf = tf_buffer_->lookupTransform(
                "map", "base_footprint",
                tf2::TimePointZero);
            std::lock_guard<std::mutex> lk(mutex_);
            robot_.x   = tf.transform.translation.x;
            robot_.y   = tf.transform.translation.y;
            robot_.yaw = quat_to_yaw(tf.transform.rotation);
        } catch (const tf2::TransformException&) {}
    }

    void publish_goal(double x, double y, double theta) {
        auto msg = std_msgs::msg::Float32MultiArray();
        msg.data = {static_cast<float>(x),
                    static_cast<float>(y),
                    static_cast<float>(theta)};
        goal_pub_->publish(msg);
    }

    void publish_motor_shutdown(bool shutdown) {
        std_msgs::msg::Bool msg;
        msg.data = shutdown;
        motor_shutdown_pub_->publish(msg);
    }

    void stop() { shutting_down_ = true; }

private:
    int win_w_{800}, win_h_{800}, tiles_w_{200}, tiles_h_{200};
    double fps_{30.0}, robot_w_{0.71}, robot_l_{0.78};
    std::atomic<bool> shutting_down_{false};

    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr path_sub_;
    rclcpp::Subscription<walker_interfaces::msg::LocalView>::SharedPtr view_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr transform_sub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr goal_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr motor_shutdown_pub_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    static double quat_to_yaw(const geometry_msgs::msg::Quaternion& q) {
        double siny = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        return std::atan2(siny, cosy);
    }

    template<typename T>
    static TileSet pairs_to_set(const std::vector<T>& arr) {
        TileSet out;
        out.reserve(arr.size() / 2);
        for (std::size_t i = 0; i + 1 < arr.size(); i += 2)
            out.emplace(static_cast<int>(arr[i]), static_cast<int>(arr[i + 1]));
        return out;
    }

    void path_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (shutting_down_) return;
        const auto& d = msg->data;
        std::vector<TileCoord> path;
        if (!d.empty() && d.size() % 2 == 0) {
            std::size_t N = d.size() / 2;
            path.reserve(N);
            for (std::size_t i = 0; i < N; ++i)
                path.emplace_back(static_cast<int>(std::round(d[i])),
                                  static_cast<int>(std::round(d[i + N])));
        }
        std::lock_guard<std::mutex> lk(mutex_);
        path_local_ = std::move(path);
    }

    void view_transform_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (shutting_down_) return;
        const auto& d = msg->data;
        if (d.size() < 5) return;
        double origin_x = d[0], origin_y = d[1];
        int ox = static_cast<int>(std::round(d[2]));
        int oy = static_cast<int>(std::round(d[3]));
        double res = d[4];
        std::lock_guard<std::mutex> lk(mutex_);
        world_snap_.grid_res  = res;
        world_snap_.grid_ox   = origin_x - ox * res;
        world_snap_.grid_oy   = origin_y - oy * res;
        world_snap_.origin_x  = ox;
        world_snap_.origin_y  = oy;
    }

    void local_view_callback(const walker_interfaces::msg::LocalView::SharedPtr msg) {
        if (shutting_down_) return;

        // Build tile sets outside the lock — expensive for large maps.
        auto local_free      = pairs_to_set(msg->free);
        auto local_obs       = pairs_to_set(msg->obstacles);
        auto inflated        = pairs_to_set(msg->inflated);
        auto safety_inflated = pairs_to_set(msg->safety_inflated);
        int w = static_cast<int>(msg->width);
        int h = static_cast<int>(msg->height);

        std::lock_guard<std::mutex> lk(mutex_);
        map_.local_free      = std::move(local_free);
        map_.local_obs       = std::move(local_obs);
        map_.inflated        = std::move(inflated);
        map_.safety_inflated = std::move(safety_inflated);
        map_.view_w = w;
        map_.view_h = h;
        map_.version++;
        world_snap_.view_w = w;
        world_snap_.view_h = h;
        have_map_ = true;
    }
};

// ─── Map image builder (runs on background thread) ───────────────────────────

static QImage build_map_image(
    const MapState&      map,
    const WorldSnapshot& snap,
    bool                 use_inflation)
{
    const int w      = snap.win_w;
    const int h      = snap.win_h;
    const int tile_px = std::max(1, static_cast<int>(std::round(snap.tile_size_px())));

    QImage img(w, h, QImage::Format_RGB888);
    img.fill(QColor(30, 30, 30));

    auto fill_tile = [&](int lx, int ly, int r, int g, int b) {
        auto [xp, yp] = snap.local_to_pixel(lx, ly);
        int x0 = static_cast<int>(xp), y0 = static_cast<int>(yp);
        int x1 = std::min(x0 + tile_px, w);
        int y1 = std::min(y0 + tile_px, h);
        if (x1 <= 0 || y1 <= 0 || x0 >= w || y0 >= h) return;
        x0 = std::max(x0, 0);
        y0 = std::max(y0, 0);
        for (int row = y0; row < y1; ++row) {
            uchar* line = img.scanLine(row) + x0 * 3;
            for (int col = x0; col < x1; ++col, line += 3) {
                line[0] = static_cast<uchar>(r);
                line[1] = static_cast<uchar>(g);
                line[2] = static_cast<uchar>(b);
            }
        }
    };

    for (const auto& [lx, ly] : map.local_free)
        fill_tile(lx, ly, 180, 180, 180);

    if (use_inflation) {
        for (const auto& [lx, ly] : map.inflated)
            if (!map.local_obs.count({lx, ly}))
                fill_tile(lx, ly, 255, 165, 0);
        for (const auto& [lx, ly] : map.safety_inflated)
            if (!map.local_obs.count({lx, ly}))
                fill_tile(lx, ly, 220, 60, 60);
    }

    for (const auto& [lx, ly] : map.local_obs)
        fill_tile(lx, ly, 255, 0, 0);

    return img;
}

// ─── UIWidget ────────────────────────────────────────────────────────────────

class UIWidget : public QWidget {
public:
    explicit UIWidget(std::shared_ptr<UINode> node, QWidget* parent = nullptr)
        : QWidget(parent), node_(std::move(node))
    {
        setWindowTitle("Path Planning UI (C++)");
        setFixedSize(node_->win_w(), node_->win_h());

        // Motor on/off toggle — publishes std_msgs/Bool on /shutdown
        // (true = motors off, matching the ESP32 firmware's semantics).
        motor_btn_ = new QPushButton("Motors: ON", this);
        motor_btn_->setCheckable(true);
        motor_btn_->setGeometry(10, 10, 140, 36);
        motor_btn_->setStyleSheet(
            "QPushButton { background-color: #2e7d32; color: white;"
            "  font-weight: bold; border: 1px solid #1b5e20; border-radius: 4px; }"
            "QPushButton:checked { background-color: #c62828; border-color: #8e0000; }");
        QObject::connect(motor_btn_, &QPushButton::toggled, [this](bool motors_off) {
            motor_btn_->setText(motors_off ? "Motors: OFF" : "Motors: ON");
            node_->publish_motor_shutdown(motors_off);
        });

        timer_ = new QTimer(this);
        QObject::connect(timer_, &QTimer::timeout, [this]() { tick(); });
        timer_->start(static_cast<int>(1000.0 / node_->fps()));
    }

protected:
    void paintEvent(QPaintEvent*) override {
        // Consume any finished background rebuild.
        {
            std::lock_guard<std::mutex> lk(pending_mutex_);
            if (pending_map_.has_value()) {
                map_pixmap_         = QPixmap::fromImage(pending_map_->image);
                pixmap_snap_        = pending_map_->snap;
                cached_map_version_ = pending_map_->version;
                pending_map_.reset();
            }
        }

        // Snapshot all rendering state under one lock acquisition.
        WorldSnapshot snap;
        std::vector<TileCoord> path;
        RobotState robot;
        std::array<double, 3> goal_posture{};
        {
            std::lock_guard<std::mutex> lk(node_->mutex_);
            snap         = node_->world_snap_;
            path         = node_->path_local_;
            robot        = node_->robot_;
            goal_posture = node_->goal_posture_;
        }
        auto click_pts = click_pts_;  // main-thread only, no lock needed

        // Camera-follow rendering: the camera tracks the robot and the world
        // scrolls beneath it.  The camera anchor is LOW-PASS FILTERED so that
        // localisation jitter (SLAM scan-match corrections on the real robot)
        // nudges the robot marker instead of shaking the whole map.  Every
        // drawable is shifted so the camera anchor lands on the window
        // centre; because the shift is computed per snapshot, a planner view
        // recenter (which jumps the view origin by the whole deadband) is a
        // pure content swap with no visible jump, and a still-stale pixmap
        // is drawn aligned via ITS OWN snapshot until the rebuild lands.
        const double cx = width() / 2.0;
        const double cy = height() / 2.0;
        const double dt = 1.0 / std::max(1.0, node_->fps());
        constexpr double kCameraTau = 0.35;  // s — follow lag time constant
        const double alpha = dt / (kCameraTau + dt);
        if (!cam_init_ || std::hypot(robot.x - cam_x_, robot.y - cam_y_) > 3.0) {
            cam_x_ = robot.x;  // first fix or teleport: snap, don't glide
            cam_y_ = robot.y;
            cam_init_ = true;
        } else {
            cam_x_ += alpha * (robot.x - cam_x_);
            cam_y_ += alpha * (robot.y - cam_y_);
        }
        auto [cpx, cpy] = snap.world_to_pixel_f(cam_x_, cam_y_);
        const double offx = cx - cpx;
        const double offy = cy - cpy;

        // Trim path: start drawing at the robot's projection onto the path.
        // The published path is the SPARSE simplified one (corner waypoints,
        // possibly metres apart), so trimming at the nearest VERTEX leaves
        // the leg behind the robot visible for half of every segment — the
        // drawn line appears to lag the robot.  Projecting onto the segments
        // keeps the path head glued to the robot.
        double head_lx = 0.0, head_ly = 0.0;   // fractional local tile coords
        bool have_head = false;
        if (path.size() > 1) {
            const double rlx = (robot.x - snap.grid_ox) / snap.grid_res - snap.origin_x;
            const double rly = (robot.y - snap.grid_oy) / snap.grid_res - snap.origin_y;
            int best_i = 0;
            double best_d = std::numeric_limits<double>::max();
            double best_px = 0.0, best_py = 0.0;
            for (int i = 0; i + 1 < static_cast<int>(path.size()); ++i) {
                const double ax = path[i].first,     ay = path[i].second;
                const double sx = path[i+1].first  - ax;
                const double sy = path[i+1].second - ay;
                const double len2 = sx * sx + sy * sy;
                double t = len2 > 1e-9 ? ((rlx - ax) * sx + (rly - ay) * sy) / len2 : 0.0;
                t = std::max(0.0, std::min(1.0, t));
                const double px_ = ax + t * sx, py_ = ay + t * sy;
                const double d = (rlx - px_) * (rlx - px_) + (rly - py_) * (rly - py_);
                if (d < best_d) { best_d = d; best_i = i; best_px = px_; best_py = py_; }
            }
            head_lx = best_px; head_ly = best_py; have_head = true;
            path.erase(path.begin(), path.begin() + best_i + 1);
        }

        QPainter p(this);
        p.fillRect(rect(), QColor(30, 30, 30));

        if (!map_pixmap_.isNull()) {
            auto [cpx_pix, cpy_pix] = pixmap_snap_.world_to_pixel_f(cam_x_, cam_y_);
            p.drawPixmap(QPointF(cx - cpx_pix, cy - cpy_pix), map_pixmap_);
        }

        // Path — drawn from the robot's projection point through the
        // remaining waypoints.
        if (have_head && !path.empty()) {
            p.setPen(QPen(QColor(255, 255, 0), 2));
            auto [hx, hy] = snap.local_to_pixel_f(head_lx, head_ly);
            double prev_x = hx + offx, prev_y = hy + offy;
            for (const auto & tile : path) {
                auto [x1, y1] = snap.local_to_pixel(tile.first, tile.second);
                p.drawLine(static_cast<int>(prev_x), static_cast<int>(prev_y),
                           static_cast<int>(x1 + offx), static_cast<int>(y1 + offy));
                prev_x = x1 + offx;
                prev_y = y1 + offy;
            }
        }

        // Robot — near the window centre, trailing the smoothed camera
        auto [rpx, rpy] = snap.world_to_pixel_f(robot.x, robot.y);
        draw_robot(p, snap, rpx + offx, rpy + offy, robot.yaw,
                   QColor(0, 255, 0), QColor(0, 200, 255));

        // Goal
        draw_goal(p, snap, click_pts, goal_posture, offx, offy);
    }

    void mousePressEvent(QMouseEvent* event) override {
        if (event->button() != Qt::LeftButton) return;
        WorldSnapshot snap;
        RobotState robot;
        {
            std::lock_guard<std::mutex> lk(node_->mutex_);
            snap  = node_->world_snap_;
            robot = node_->robot_;
        }
        // Undo the camera-follow shift applied in paintEvent so the click
        // lands on the world cell that was actually under the cursor.
        const double anchor_x = cam_init_ ? cam_x_ : robot.x;
        const double anchor_y = cam_init_ ? cam_y_ : robot.y;
        auto [cpx, cpy] = snap.world_to_pixel_f(anchor_x, anchor_y);
        const double offx = width() / 2.0 - cpx;
        const double offy = height() / 2.0 - cpy;
        auto [lx, ly] = snap.pixel_to_local(event->x() - offx, event->y() - offy);
        if (!snap.in_bounds(lx, ly)) return;
        auto [wx, wy] = snap.local_to_world_center(lx, ly);
        click_pts_.emplace_back(wx, wy);
        if (click_pts_.size() == 2) {
            auto [gx, gy] = click_pts_[0];
            double theta = std::atan2(click_pts_[1].second - click_pts_[0].second,
                                      click_pts_[1].first  - click_pts_[0].first);
            {
                std::lock_guard<std::mutex> lk(node_->mutex_);
                node_->goal_posture_ = {gx, gy, theta};
            }
            node_->publish_goal(gx, gy, theta);
            click_pts_.clear();
        }
    }

    void closeEvent(QCloseEvent* event) override {
        timer_->stop();
        node_->stop();
        event->accept();
    }

private:
    void tick() {
        node_->update_tf();

        // Check if a new map version is available and no rebuild is running.
        int current_version;
        MapState   map_snapshot;
        WorldSnapshot snap_snapshot;
        bool need_rebuild = false;
        {
            std::lock_guard<std::mutex> lk(node_->mutex_);
            current_version = node_->map_.version;
            if (current_version != cached_map_version_ && !rebuild_in_progress_) {
                std::lock_guard<std::mutex> plk(pending_mutex_);
                if (!pending_map_.has_value()) {
                    map_snapshot  = node_->map_;   // copy tile sets
                    snap_snapshot = node_->world_snap_;
                    need_rebuild  = true;
                }
            }
        }

        if (need_rebuild) {
            rebuild_in_progress_ = true;
            bool use_inf = node_->use_inflation_;
            std::thread([this, ver = current_version,
                         map  = std::move(map_snapshot),
                         snap = snap_snapshot,
                         use_inf]() mutable {
                QImage img = build_map_image(map, snap, use_inf);
                {
                    std::lock_guard<std::mutex> lk(pending_mutex_);
                    pending_map_ = PendingMap{ver, std::move(img), snap};
                }
                rebuild_in_progress_ = false;
            }).detach();
        }

        update();
    }

    void draw_robot(
        QPainter&    p,
        const WorldSnapshot& snap,
        double px, double py, double theta,
        QColor color_poly, QColor color_arrow)
    {
        if (px < 0 || py < 0) return;
        double t      = snap.tile_size_px();
        double hw     = (node_->robot_width()  / snap.grid_res) * t / 2.0;
        double hl     = (node_->robot_length() / snap.grid_res) * t / 2.0;
        double ct     = std::cos(theta + M_PI / 2.0);
        double st     = std::sin(theta + M_PI / 2.0);
        double cox    = hl * ct;
        double coy    = -hl * st;
        double cx = px + cox, cy = py + coy;

        const std::array<std::pair<double,double>, 4> corners = {
            std::pair{+hl, +hw}, {+hl, -hw}, {-hl, -hw}, {-hl, +hw}
        };
        QPolygon poly;
        for (auto [lx, ly] : corners) {
            poly << QPoint(static_cast<int>(cx + lx * ct + ly * st),
                           static_cast<int>(cy - lx * st + ly * ct));
        }
        p.setPen(QPen(color_poly, 2));
        p.setBrush(Qt::NoBrush);
        p.drawPolygon(poly);
        p.setPen(QPen(color_arrow, 3));
        p.drawLine(static_cast<int>(cx), static_cast<int>(cy),
                   static_cast<int>(cx + cox), static_cast<int>(cy + coy));
        p.setPen(Qt::NoPen);
        p.setBrush(color_poly);
        p.drawEllipse(static_cast<int>(px) - 3, static_cast<int>(py) - 3, 6, 6);
    }

    void draw_goal(
        QPainter&    p,
        const WorldSnapshot& snap,
        const std::vector<std::pair<double,double>>& click_pts,
        const std::array<double, 3>& goal_posture,
        double offx, double offy)
    {
        if (click_pts.size() == 1) {
            auto [px, py] = snap.world_to_pixel_f(click_pts[0].first, click_pts[0].second);
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(255, 0, 0));
            p.drawEllipse(static_cast<int>(px + offx) - 10, static_cast<int>(py + offy) - 10, 20, 20);
        } else {
            auto [px, py] = snap.world_to_pixel_f(goal_posture[0], goal_posture[1]);
            draw_robot(p, snap, px + offx, py + offy, goal_posture[2],
                       QColor(255, 0, 0), QColor(0, 0, 255));
        }
    }

    std::shared_ptr<UINode> node_;
    QTimer* timer_{nullptr};
    QPushButton* motor_btn_{nullptr};

    struct PendingMap {
        int version;
        QImage image;
        WorldSnapshot snap;  // geometry the image was built with
    };

    QPixmap map_pixmap_;
    WorldSnapshot pixmap_snap_;  // geometry of map_pixmap_
    int cached_map_version_{-1};

    // Low-pass-filtered camera anchor (world metres); main thread only.
    double cam_x_{0.0}, cam_y_{0.0};
    bool cam_init_{false};

    std::mutex pending_mutex_;
    std::optional<PendingMap> pending_map_;
    std::atomic<bool> rebuild_in_progress_{false};

    std::vector<std::pair<double, double>> click_pts_;
};

// ─── main ─────────────────────────────────────────────────────────────────────

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<UINode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);

    std::thread ros_thread([&executor]() { executor.spin(); });

    QApplication app(argc, argv);
    UIWidget widget(node);
    widget.show();

    int result = app.exec();

    node->stop();
    executor.cancel();
    if (ros_thread.joinable()) ros_thread.join();
    rclcpp::shutdown();

    return result;
}

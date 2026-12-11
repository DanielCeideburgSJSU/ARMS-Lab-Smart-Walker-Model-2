"""Smart walker obstacle guard.

Sits between the handle controller and the wheel driver:
    velocity_publisher --/input_twist--> obstacle_guard --/input_twist_safe--> cmd_vel_to_wheels
Uses the front LiDAR (/scan_filtered) to slow and then stop FORWARD motion when something is in
the walker's path, and to stop TURNING the front into something. Reverse speed is not limited
(the LiDAR cannot see behind; reverse speed is capped low by the walker settings).
Fail-safe: if LiDAR data is older than 0.5 s, forward motion and turning are blocked.

TURN CHECK (swept arc, 2026-11-24): the walker turns about the middle of its wheel axle, so the
frame's front corners swing on a circle. For each LiDAR point the guard works out how far the
walker could turn left / right (in degrees) before the frame (plus a 5 cm margin) would reach it.
Turning slows as that room shrinks and stops at about 2 degrees. A wall straight ahead no longer
blocks turning unless the swinging corners would actually reach it.

Tuning lives in ~/walker_settings.txt (metres):
    obstacle_guard = yes            # no = pass everything through unchanged (testing only)
    obstacle_slow_distance = 1.0    # start slowing when something is this close in front of the LiDAR
    obstacle_stop_distance = 0.40   # full stop for forward motion at this distance
    obstacle_path_half_width = 0.40 # half the width of the path checked ahead (walker 0.66 m wide + 7 cm each side)
    frame_front = 1.14              # axle centre -> very front of the frame (measured 45 in)
    frame_half_width = 0.355        # half the widest part of the frame (measured 28 in)
    lidar_ahead_of_axle = 1.12      # LiDAR centre ahead of the axle centre
"""
import math, os, time
SETTINGS = os.path.expanduser("~/walker_settings.txt")
DEFAULTS = {"obstacle_guard": 1.0, "obstacle_slow_distance": 1.0, "obstacle_stop_distance": 0.40,
            "obstacle_path_half_width": 0.40,
            "frame_front": 1.14, "frame_half_width": 0.355, "lidar_ahead_of_axle": 1.12}
TURN_MARGIN = 0.05                   # m kept between the swinging frame and anything
TURN_STOP, TURN_SLOW = 0.035, 0.25   # rad of turning room: stop below ~2 deg, full speed above ~14 deg
SWEEP_MAX, SWEEP_STEP = 0.50, 0.02   # rad: how far ahead the turn is checked, and in what steps
STALE = 0.5


def read_settings():
    out = dict(DEFAULTS)
    try:
        with open(SETTINGS) as fh:
            for line in fh:
                line = line.split("#", 1)[0].strip()
                if "=" not in line:
                    continue
                k, v = [x.strip().lower() for x in line.split("=", 1)]
                if k not in DEFAULTS:
                    continue
                if v in ("yes", "y", "true", "on"):
                    out[k] = 1.0
                elif v in ("no", "n", "false", "off"):
                    out[k] = 0.0
                else:
                    try:
                        out[k] = float(v)
                    except ValueError:
                        pass
    except OSError:
        pass
    return out


def ramp(d, stop, slow):
    if d <= stop:
        return 0.0
    if d >= slow:
        return 1.0
    return (d - stop) / (slow - stop)


def turn_room(points, front_x, half, side):
    """Radians the walker can turn (side +1 = left, -1 = right) about the axle before the frame
    rectangle [0..front_x] x [-half..half], grown by TURN_MARGIN, reaches any point.
    points: (X, Y) in metres in the axle frame (X forward, Y left). Capped at SWEEP_MAX."""
    fx, hw = front_x + TURN_MARGIN, half + TURN_MARGIN
    steps = int(round(SWEEP_MAX / SWEEP_STEP))
    trig = [(math.cos(k * SWEEP_STEP), math.sin(k * SWEEP_STEP)) for k in range(steps + 1)]
    room = SWEEP_MAX
    for X, Y in points:
        for k, (c, s) in enumerate(trig):
            th = k * SWEEP_STEP
            if th >= room:
                break
            # where the point sits relative to the walker after it has turned th
            xr = X * c + side * Y * s
            yr = -side * X * s + Y * c
            if 0.0 <= xr <= fx and abs(yr) <= hw:
                room = th
                break
    return room


def clearances(ranges, angle_min, angle_inc, range_min, half_width, cfg):
    """Return (front distance in the path from the LiDAR in m, left turn room, right turn room in rad)."""
    lx, front_x, half = cfg["lidar_ahead_of_axle"], cfg["frame_front"], cfg["frame_half_width"]
    reach = math.hypot(front_x + TURN_MARGIN, half + TURN_MARGIN)   # farthest a frame corner swings
    front, near = 99.0, []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < max(range_min, 0.12) or r > 12.0:
            continue
        a = angle_min + i * angle_inc
        x, y = r * math.cos(a), r * math.sin(a)
        if x > 0.0 and abs(y) <= half_width:
            front = min(front, x)
        X, Y = x + lx, y                                    # into the axle frame
        if math.hypot(X, Y) > reach:
            continue                                        # the swinging frame can never reach it
        if 0.0 <= X <= front_x and abs(Y) <= half:
            continue                                        # inside the frame outline: the walker itself
        near.append((X, Y))
    return front, turn_room(near, front_x, half, +1), turn_room(near, front_x, half, -1)


def limits(v, w, front, left, right, cfg, scan_ok):
    """Speed factors (for forward speed, for turning). left/right = turning room in radians."""
    if cfg["obstacle_guard"] <= 0:
        return 1.0, 1.0
    if not scan_ok:
        return (0.0 if v > 0 else 1.0), 0.0
    fv = ramp(front, cfg["obstacle_stop_distance"], cfg["obstacle_slow_distance"]) if v > 0 else 1.0
    if w > 0:
        fw = ramp(left, TURN_STOP, TURN_SLOW)
    elif w < 0:
        fw = ramp(right, TURN_STOP, TURN_SLOW)
    else:
        fw = 1.0
    return fv, fw


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class Guard(Node):
        def __init__(self):
            super().__init__("obstacle_guard")
            self.cfg, self.cfg_t = read_settings(), time.time()
            self.front = self.left = self.right = 99.0
            self.scan_t = 0.0
            self.fv = self.fw = 1.0
            self.last_t = time.time()
            self.pub = None
            self.stamped = False
            self.last_log = 0.0
            self.create_subscription(LaserScan, "scan_filtered", self.on_scan, qos_profile_sensor_data)
            self.find_timer = self.create_timer(0.5, self.find_input)
            print("[obstacle_guard] waiting for /input_twist and /scan_filtered ...", flush=True)

        def find_input(self):
            types = dict(self.get_topic_names_and_types()).get("/input_twist")
            if not types:
                return
            t = types[0]
            if t == "geometry_msgs/msg/TwistStamped":
                from geometry_msgs.msg import TwistStamped as M
                self.stamped = True
            elif t == "geometry_msgs/msg/Twist":
                from geometry_msgs.msg import Twist as M
            else:
                print(f"[obstacle_guard] /input_twist has unexpected type {t} - not starting", flush=True)
                self.find_timer.cancel()
                return
            self.pub = self.create_publisher(M, "input_twist_safe", 10)
            self.create_subscription(M, "input_twist", self.on_twist, 10)
            self.find_timer.cancel()
            print(f"[obstacle_guard] running: /input_twist ({t}) -> /input_twist_safe", flush=True)

        def on_scan(self, m):
            self.front, self.left, self.right = clearances(m.ranges, m.angle_min, m.angle_increment,
                                                           m.range_min, self.cfg["obstacle_path_half_width"],
                                                           self.cfg)
            self.scan_t = time.time()

        def on_twist(self, m):
            now = time.time()
            if now - self.cfg_t > 2.0:
                self.cfg, self.cfg_t = read_settings(), now
            t = m.twist if self.stamped else m
            v, w = t.linear.x, t.angular.z
            ok = now - self.scan_t < STALE
            tv, tw = limits(v, w, self.front, self.left, self.right, self.cfg, ok)
            dt = min(max(now - self.last_t, 0.0), 0.2)
            self.last_t = now
            # smooth the factors: slow down quickly, recover gently (no jerks)
            self.fv = tv if tv < self.fv else min(tv, self.fv + 1.0 * dt)
            self.fw = tw if tw < self.fw else min(tw, self.fw + 1.0 * dt)
            if v > 0:
                # forward: slow the whole motion (both wheels), so one wheel can't keep driving into it
                t.linear.x = v * self.fv
                t.angular.z = w * min(self.fw, self.fv)
            else:
                t.angular.z = w * self.fw
            self.pub.publish(m)
            if now - self.last_log > 1.0 and (self.fv < 0.999 or self.fw < 0.999 or not ok):
                self.last_log = now
                why = "LIDAR DATA MISSING - forward/turn blocked" if not ok else \
                      (f"ahead {self.front:4.2f} m  turn room left {math.degrees(self.left):4.1f} deg"
                       f"  right {math.degrees(self.right):4.1f} deg")
                print(f"[obstacle_guard] limiting: speed x{self.fv:.2f} turn x{self.fw:.2f} | {why}", flush=True)

    rclpy.init()
    rclpy.spin(Guard())


if __name__ == "__main__":
    main()

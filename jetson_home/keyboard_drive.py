#!/usr/bin/env python3
"""keyboard_drive: drive the walker with the arrow keys (2026-11-24).

Opens a small window. Click it, then HOLD the keys:

    Up              both wheels forward
    Down            both wheels reverse
    Up + Right      hold the RIGHT wheel, LEFT wheel forward   -> pivot right
    Up + Left       hold the LEFT wheel, RIGHT wheel forward   -> pivot left
    Down + Right    hold the RIGHT wheel, LEFT wheel reverse   -> back up, rear swings right
    Down + Left     hold the LEFT wheel, RIGHT wheel reverse   -> back up, rear swings left
    Right alone     spin on the spot to the right (slowly)
    Left alone      spin on the spot to the left (slowly)
    nothing held    stop          (also stops if the window loses focus)
    Esc             stop and quit

Publishes wheel speeds (rad/s, std_msgs/Float64) on /left_wheel_velocity and
/right_wheel_velocity at 20 Hz, zeros when idle. Nothing else may publish wheel
speeds at the same time: stop walker_start.sh / velocity_publisher and
walker_nav.launch.py first.

Safety:
  * The same LiDAR checks as ~/obstacle_guard.py (imported from it, settings from
    ~/walker_settings.txt): forward slows and stops in front of obstacles, turning
    stops before the frame swings into something. No fresh scan on /scan_filtered
    = forward and turning blocked (reverse straight still works).
  * Reverse is NOT checked - the LiDAR cannot see behind. Look behind first.
  * Speeds ramp up gently and stop quickly.
  * The wheels must be unlocked first: ~/unlock.sh

TWO MODES
  python3 ~/keyboard_drive.py --nav    use WITH walker_nav.launch.py: click goals in the
                   planner window AND drive with the keys. Sends /keyboard_twist to
                   nav_bridge; a held key takes over from the planner, and 1 s after you
                   let go the planner carries on to the goal. Speed caps, ramps and the
                   obstacle guard are applied downstream (nav_bridge -> obstacle_guard).
  python3 ~/keyboard_drive.py          keyboard only (no navigation running): drives the
                   wheel topics directly, with the obstacle checks built in (below).

Options:
  --nav            send to the navigation bridge instead of the wheels
  --forward 0.15   forward wheel speed, m/s (default 0.15, the walker's cap)
  --reverse 0.06   reverse wheel speed, m/s (default 0.06)
  --spin 0.08      wheel speed for spinning on the spot, m/s (default 0.08)
  --no-guard       skip the LiDAR checks (wheels-off / on-blocks testing ONLY)
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.expanduser("~"))

WHEEL_RADIUS = 0.1175   # m (wheel diameter 0.235)
TRACK = 0.66            # m between the wheels
RATE_HZ = 20.0
SPEED_UP = 0.30         # m/s^2 per wheel
SLOW_DOWN = 0.60        # m/s^2 per wheel
SCAN_STALE = 0.5        # s
RELEASE_DELAY_MS = 60   # X key auto-repeat sends release+press pairs; ignore releases shorter than this


def wheel_targets(keys, fwd, rev, spin):
    """Target (left, right) wheel speeds in m/s for the set of held keys."""
    up, down = "Up" in keys, "Down" in keys
    left, right = "Left" in keys, "Right" in keys
    if up and down:
        return 0.0, 0.0
    if up or down:
        s = fwd if up else -rev
        if left and right:
            return s, s
        if right:
            return s, 0.0          # hold the right wheel
        if left:
            return 0.0, s          # hold the left wheel
        return s, s
    if right and not left:
        return spin, -spin         # spin right on the spot
    if left and not right:
        return -spin, spin         # spin left on the spot
    return 0.0, 0.0


def apply_guard(vl, vr, guard, front, room_l, room_r, cfg, scan_ok):
    """Run (left, right) wheel speeds in m/s through the obstacle_guard rules."""
    v = (vl + vr) / 2.0
    w = (vr - vl) / TRACK
    fv, fw = guard.limits(v, w, front, room_l, room_r, cfg, scan_ok)
    if v > 0:
        v, w = v * fv, w * min(fw, fv)
    else:
        w = w * fw
    return v - w * TRACK / 2.0, v + w * TRACK / 2.0, fv, fw


def step(cur, target, dt):
    if cur == target:
        return cur
    speeding_up = abs(target) > abs(cur) and (cur == 0.0 or (target > 0) == (cur > 0))
    lim = (SPEED_UP if speeding_up else SLOW_DOWN) * dt
    return cur + max(-lim, min(lim, target - cur))


def main():
    ap = argparse.ArgumentParser(description="Drive the walker with the arrow keys.")
    ap.add_argument("--forward", type=float, default=0.15)
    ap.add_argument("--reverse", type=float, default=0.06)
    ap.add_argument("--spin", type=float, default=0.08)
    ap.add_argument("--no-guard", action="store_true")
    ap.add_argument("--nav", action="store_true")
    a = ap.parse_args()
    if a.nav:
        a.no_guard = True      # nav_bridge -> obstacle_guard does the checks downstream
    fwd, rev, spin = min(abs(a.forward), 0.15), min(abs(a.reverse), 0.10), min(abs(a.spin), 0.15)

    try:
        import tkinter as tk
    except ImportError:
        print("tkinter is missing. Install it once with:  sudo apt install python3-tk")
        sys.exit(1)

    guard = None
    if not a.no_guard:
        try:
            import obstacle_guard as guard
        except ImportError:
            print("Cannot find ~/obstacle_guard.py - put it in your home folder, or use --no-guard on blocks.")
            sys.exit(1)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Float64
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import Twist

    rclpy.init()
    node = Node("keyboard_drive")
    if a.nav:
        pub_kb = node.create_publisher(Twist, "/keyboard_twist", 10)
    else:
        pub_l = node.create_publisher(Float64, "/left_wheel_velocity", 10)
        pub_r = node.create_publisher(Float64, "/right_wheel_velocity", 10)
    st = {"front": 99.0, "room_l": 1.0, "room_r": 1.0, "scan_t": 0.0,
          "cfg": guard.read_settings() if guard else {}, "cfg_t": time.time()}

    def on_scan(m):
        st["front"], st["room_l"], st["room_r"] = guard.clearances(
            m.ranges, m.angle_min, m.angle_increment, m.range_min,
            st["cfg"]["obstacle_path_half_width"], st["cfg"])
        st["scan_t"] = time.time()

    if guard:
        node.create_subscription(LaserScan, "/scan_filtered", on_scan, qos_profile_sensor_data)

    def publish(vl, vr):
        if a.nav:
            t = Twist()
            t.linear.x = (vl + vr) / 2.0
            t.angular.z = (vr - vl) / TRACK
            pub_kb.publish(t)
            return
        ml, mr = Float64(), Float64()
        ml.data, mr.data = vl / WHEEL_RADIUS, vr / WHEEL_RADIUS
        pub_l.publish(ml)
        pub_r.publish(mr)

    # ---- window ----
    root = tk.Tk()
    root.title("Walker keyboard drive")
    root.geometry("520x330")
    tk.Label(root, justify="left", font=("Monospace", 11), text=(
        "Click here, then HOLD the arrow keys.\n"
        "Up = forward      Down = reverse\n"
        "Up+Right / Up+Left = pivot (holds that side's wheel)\n"
        "Down+Right / Down+Left = reverse pivot\n"
        "Right or Left alone = spin on the spot\n"
        "Let go = stop      Esc = quit\n"
        "REVERSE IS NOT CHECKED - look behind!")).pack(padx=10, pady=8, anchor="w")
    status = tk.Label(root, justify="left", font=("Monospace", 12, "bold"), text="")
    status.pack(padx=10, pady=4, anchor="w")
    guard_txt = tk.Label(root, justify="left", font=("Monospace", 10), text="")
    guard_txt.pack(padx=10, pady=2, anchor="w")

    held, pending = set(), {}
    arrows = ("Up", "Down", "Left", "Right")

    def press(e):
        k = e.keysym
        if k == "Escape":
            quit_all()
            return
        if k in arrows:
            if k in pending:
                root.after_cancel(pending.pop(k))
            held.add(k)

    def release(e):
        k = e.keysym
        if k in arrows:
            if k in pending:
                root.after_cancel(pending.pop(k))
            pending[k] = root.after(RELEASE_DELAY_MS, lambda: (held.discard(k), pending.pop(k, None)))

    def focus_out(_e):
        held.clear()

    root.bind("<KeyPress>", press)
    root.bind("<KeyRelease>", release)
    root.bind("<FocusOut>", focus_out)

    cur = {"l": 0.0, "r": 0.0}
    dt = 1.0 / RATE_HZ
    running = {"on": True}

    def tick():
        if not running["on"]:
            return
        rclpy.spin_once(node, timeout_sec=0.0)
        now = time.time()
        tl, tr = wheel_targets(held, fwd, rev, spin)
        gtxt = ("NAV mode: keys override the planner; obstacle guard applied downstream"
                if a.nav else "LiDAR checks OFF (--no-guard)")
        if guard:
            if now - st["cfg_t"] > 2.0:
                st["cfg"], st["cfg_t"] = guard.read_settings(), now
            scan_ok = now - st["scan_t"] < SCAN_STALE
            tl, tr, fv, fw = apply_guard(tl, tr, guard, st["front"], st["room_l"], st["room_r"],
                                         st["cfg"], scan_ok)
            if not scan_ok:
                gtxt = "NO LIDAR on /scan_filtered - forward/turn blocked"
            else:
                gtxt = (f"ahead {st['front']:.2f} m  turn room L {math.degrees(st['room_l']):.0f} deg"
                        f"  R {math.degrees(st['room_r']):.0f} deg   speed x{fv:.2f} turn x{fw:.2f}")
        if a.nav:
            cur["l"], cur["r"] = tl, tr      # nav_bridge does the ramping
        else:
            cur["l"], cur["r"] = step(cur["l"], tl, dt), step(cur["r"], tr, dt)
        if abs(cur["l"]) < 1e-4:
            cur["l"] = 0.0
        if abs(cur["r"]) < 1e-4:
            cur["r"] = 0.0
        publish(cur["l"], cur["r"])
        keys = "+".join(k for k in arrows if k in held) or "none"
        status.config(text=f"keys: {keys:12s}  left {cur['l']:+.2f}  right {cur['r']:+.2f} m/s"
                           + ("  (asked)" if a.nav else ""))
        guard_txt.config(text=gtxt)
        root.after(int(dt * 1000), tick)

    def quit_all():
        running["on"] = False
        for _ in range(5):
            publish(0.0, 0.0)
            time.sleep(0.02)
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", quit_all)
    print("[keyboard_drive] window open - click it and hold the arrow keys. Esc to quit.", flush=True)
    root.after(0, tick)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(5):
                publish(0.0, 0.0)
                time.sleep(0.02)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

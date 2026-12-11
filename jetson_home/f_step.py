#!/usr/bin/env python3
"""Test F: wheel-speed step, all in one.
Usage:   python3 ~/f_step.py F-1.0-01 1.0
Walker on blocks, agents running, nothing else commanding the wheels.

Sends both wheel commands from ONE timer (20 Hz): 3 s of 0, then the step for 5 s,
then 0 again. Logs /encoder_data itself, saves ~/tests/<name>.csv, prints the
results, and appends them to ~/tests/F_results.csv.
"""
import sys, os, csv, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState

PRE, STEP, POST, RATE = 3.0, 5.0, 2.0, 20.0


class StepTest(Node):
    def __init__(self, speed):
        super().__init__("f_step_test")
        self.speed = speed
        self.pub_l = self.create_publisher(Float64, "/left_wheel_velocity", 10)
        self.pub_r = self.create_publisher(Float64, "/right_wheel_velocity", 10)
        # sensor-data QoS matches both reliable and best-effort publishers
        self.create_subscription(JointState, "/encoder_data", self.on_enc, qos_profile_sensor_data)
        self.enc = []    # (t_recv, t_hdr, pos_left, pos_right)
        self.cmds = []   # (t, value)
        self.t0 = None
        self.done = False

    def now(self):
        return time.monotonic()

    def on_enc(self, m):
        if len(m.position) < 2:
            return
        hdr = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.enc.append((self.now(), hdr, float(m.position[0]), float(m.position[1])))

    def start(self):
        self.t0 = self.now()
        self.create_timer(1.0 / RATE, self.tick)

    def tick(self):
        t = self.now() - self.t0
        v = self.speed if PRE <= t < PRE + STEP else 0.0
        msg = Float64(); msg.data = v
        self.pub_l.publish(msg); self.pub_r.publish(msg)
        self.cmds.append((self.now(), v))
        if t >= PRE + STEP + POST:
            self.done = True


def cross_time(t, v, level):
    idx = np.where(v >= level)[0]
    if len(idx) == 0:
        return np.nan
    i = idx[0]
    if i == 0:
        return t[0]
    return t[i - 1] + (level - v[i - 1]) * (t[i] - t[i - 1]) / (v[i] - v[i - 1])


def analyse(enc, cmds, speed):
    enc = np.array(enc)
    t_recv, t_hdr, pos = enc[:, 0], enc[:, 1], enc[:, 2:4]
    order = np.argsort(t_hdr, kind="stable") if np.ptp(t_hdr) > 1.0 else np.arange(len(t_hdr))
    t_recv, t_hdr, pos = t_recv[order], t_hdr[order], pos[order]
    if np.all(np.diff(t_hdr) > 0) and np.median(np.diff(t_hdr)) > 0.01:
        t = t_hdr + np.percentile(t_recv - t_hdr, 5); clock = "board"; W = 2
    else:
        t = t_recv; clock = "jetson"; W = 4
    step_t = [c[0] for c in cmds if c[1] != 0.0]
    t_on, t_off = step_t[0], step_t[-1]
    t = t - t_on
    T = t_off - t_on
    tm, spd = [], []
    for i in range(W, len(t) - W):
        tt = t[i - W:i + W + 1]
        if tt[-1] - tt[0] < 1e-3:
            continue
        slope = np.polyfit(tt - tt.mean(), pos[i - W:i + W + 1], 1)[0]
        tm.append(t[i]); spd.append(np.abs(slope))
    tm, spd = np.array(tm), np.array(spd)
    win = (tm >= 0) & (tm <= T)
    tail = win & (tm >= T - 2.0)
    left_f, right_f = spd[tail, 0].mean(), spd[tail, 1].mean()
    res = {"clock": clock, "n_enc": len(t), "left": left_f, "right": right_f}
    for k, v in (("L", spd[:, 0]), ("R", spd[:, 1]), ("avg", spd.mean(axis=1))):
        vw, tw = v[win], tm[win]
        final = v[tail].mean()
        t10, t90 = cross_time(tw, vw, 0.1 * final), cross_time(tw, vw, 0.9 * final)
        res[k] = dict(final=final, tau=cross_time(tw, vw, 0.632 * final), rise=t90 - t10,
                      over=max(0.0, (vw.max() - final) / final * 100), K=final / speed)
    return res


def main():
    if len(sys.argv) < 3:
        print(__doc__); return
    name, speed = sys.argv[1], float(sys.argv[2])
    os.makedirs(os.path.expanduser("~/tests"), exist_ok=True)
    rclpy.init()
    node = StepTest(speed)

    print("Waiting for the motor board and encoders...")
    t_wait = time.monotonic()
    while rclpy.ok() and time.monotonic() - t_wait < 15:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.pub_l.get_subscription_count() > 0 and node.pub_r.get_subscription_count() > 0 and len(node.enc) > 5:
            break
    else:
        print("!!! Motor board not listening or no /encoder_data. Check the agents, then try again.")
        node.destroy_node(); rclpy.shutdown(); return

    print(f">>> 3 s of zero, then STEP to {speed} rad/s for 5 s, then stop")
    node.start()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.01)
    except KeyboardInterrupt:
        print("Stopped by Ctrl+C")
    z = Float64(); z.data = 0.0
    for _ in range(5):
        node.pub_l.publish(z); node.pub_r.publish(z); time.sleep(0.05)
    print(">>> STOP")

    raw = os.path.expanduser(f"~/tests/{name}.csv")
    with open(raw, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["kind", "t_recv", "t_hdr", "left_or_cmd", "right"])
        for e in node.enc: w.writerow(["enc", *e])
        for c in node.cmds: w.writerow(["cmd", c[0], "", c[1], ""])
    enc, cmds = list(node.enc), list(node.cmds)
    node.destroy_node(); rclpy.shutdown()

    if len(enc) < 30:
        print(f"!!! Only {len(enc)} encoder messages. Raw data saved to {raw}"); return
    r = analyse(enc, cmds, speed)
    a = r["avg"]
    print(f"\nSaved raw data: {raw}   ({r['n_enc']} encoder msgs, {r['clock']} clock)")
    print(f"{'':10}{'Final':>8}{'tau s':>8}{'Rise s':>8}{'Over %':>8}{'K':>7}")
    for k, label in (("avg", "Both"), ("L", "Left"), ("R", "Right")):
        x = r[k]
        print(f"{label:10}{x['final']:>8.3f}{x['tau']:>8.3f}{x['rise']:>8.3f}{x['over']:>8.1f}{x['K']:>7.3f}")
    if min(r["left"], r["right"]) < 0.5 * max(r["left"], r["right"]):
        print("!!! One wheel was much slower than the other. Did both wheels turn the whole 5 s?")
    out = os.path.expanduser("~/tests/F_results.csv")
    new = not os.path.exists(out)
    with open(out, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["trial", "step_rad_s", "final_rad_s", "tau_s", "rise_10_90_s", "overshoot_pct", "K"])
        w.writerow([name, speed, round(a["final"], 4), round(a["tau"], 4), round(a["rise"], 4),
                    round(a["over"], 2), round(a["K"], 4)])
    print(f"\nFor the sheet (row {name}): Final speed {a['final']:.3f}, tau {a['tau']:.3f}, "
          f"Rise time {a['rise']:.3f}, Overshoot {a['over']:.1f}")


if __name__ == "__main__":
    main()

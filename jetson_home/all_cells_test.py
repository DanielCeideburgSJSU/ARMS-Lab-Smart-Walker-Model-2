import time, rclpy
from rclpy.node import Node
from walker_interfaces.msg import HandleForces
NAMES = ["LH", "LV", "RH", "RV"]
WHAT = ["left  push/pull", "left  press down", "right push/pull", "right press down"]
class T(Node):
    def __init__(self):
        super().__init__("all_cells_test")
        now = time.time()
        self.t0 = now
        self.last = [None] * 4
        self.changed = [now] * 4
        self.spikes = [0] * 4
        self.lo = [None] * 4
        self.hi = [None] * 4
        self.got = False
        self.create_subscription(HandleForces, "force_reading", self.cb, 10)
        self.create_timer(0.25, self.show)
    def cb(self, m):
        self.got = True
        now = time.time()
        for i in range(4):
            v = float(m.data[i])
            if self.last[i] is not None:
                if abs(v - self.last[i]) > 300:
                    self.spikes[i] += 1
                if v != self.last[i]:
                    self.changed[i] = now
            self.last[i] = v
            self.lo[i] = v if self.lo[i] is None else min(self.lo[i], v)
            self.hi[i] = v if self.hi[i] is None else max(self.hi[i], v)
    def show(self):
        print("\033[H\033[J", end="")
        print(f"LOAD CELL TEST  ({time.time()-self.t0:3.0f} s)   Ctrl+C to stop\n")
        if not self.got:
            print("No data yet - press EN on the load-cell ESP32 and wait 5 s."); return
        now = time.time()
        for i in range(4):
            v = self.last[i]; lb = v / 4.448
            stuck = now - self.changed[i] > 2.0
            if stuck: status = "STUCK (no new readings)"
            elif self.spikes[i]: status = f"SPIKES: {self.spikes[i]}"
            else: status = "ok"
            bar = ("+" if v >= 0 else "-") + "#" * min(25, int(abs(lb)))
            print(f"{NAMES[i]} ({WHAT[i]})")
            print(f"   {v:8.1f} N  {lb:6.1f} lb   {bar}")
            print(f"   min {self.lo[i]:8.1f}  max {self.hi[i]:8.1f}   {status}\n")
        print("Hands off: all near 0, all 'ok'. Then press/push each handle one at a time.")
rclpy.init(); rclpy.spin(T())

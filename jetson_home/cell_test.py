import sys, time, rclpy
from rclpy.node import Node
from walker_interfaces.msg import HandleForces
NAMES = ["LH", "LV", "RH", "RV"]
ch = sys.argv[1].upper() if len(sys.argv) > 1 else "LH"
i = NAMES.index(ch)
class T(Node):
    def __init__(self):
        super().__init__("cell_test")
        self.vals, self.last, self.spikes, self.t0 = [], None, 0, time.time()
        self.create_subscription(HandleForces, "force_reading", self.cb, 10)
        self.create_timer(0.2, self.show)
    def cb(self, m):
        v = float(m.data[i])
        if self.last is not None and abs(v - self.last) > 300:
            self.spikes += 1
        self.last = v
        self.vals.append(v)
    def show(self):
        if not self.vals:
            print(ch + ": no data - press EN on the load-cell ESP32"); return
        v = self.vals[-1]; self.vals = []
        lb = v / 4.448
        bar = "#" * min(40, int(abs(lb)))
        print(f"{ch}: {v:8.1f} N  ({lb:6.1f} lb)  {'+' if v >= 0 else '-'}{bar:<40}  spikes: {self.spikes}  ({time.time()-self.t0:4.0f}s)")
rclpy.init(); rclpy.spin(T())

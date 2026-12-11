import math, time, rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
class F(Node):
    def __init__(self):
        super().__init__("lidar_find")
        self.base, self.n, self.t0, self.k = None, 0, time.time(), 0
        self.create_subscription(LaserScan, "scan", self.cb, 10)
        print("Learning the empty scene - everyone stay AWAY from the walker for 4 s...", flush=True)
    def cb(self, m):
        r = [x if math.isfinite(x) and x > 0.05 else 99.0 for x in m.ranges]
        if time.time() - self.t0 < 4.0:
            self.base = r if self.base is None else [min(a, b) for a, b in zip(self.base, r)]
            return
        if self.n == 0:
            print("Ready - now stand in front of / behind the walker.", flush=True)
        self.n += 1
        self.k += 1
        if self.k % 4: return
        hits = [(r[i], m.angle_min + i * m.angle_increment) for i in range(min(len(r), len(self.base)))
                if 0.3 < r[i] < 3.0 and r[i] < self.base[i] - 0.3]
        if not hits:
            print("nothing new", flush=True); return
        d, a = min(hits)
        near = [h[1] for h in hits if h[0] < d + 0.3]
        ang = math.degrees(math.atan2(sum(math.sin(x) for x in near), sum(math.cos(x) for x in near)))
        print(f"NEW object: {d:.2f} m at {ang:+5.0f} deg", flush=True)
rclpy.init(); rclpy.spin(F())

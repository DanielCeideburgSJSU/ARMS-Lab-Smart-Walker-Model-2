import math, rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
class A(Node):
    def __init__(self):
        super().__init__("lidar_angle")
        self.create_subscription(LaserScan, "scan", self.cb, 10)
        self.n = 0
    def cb(self, m):
        self.n += 1
        if self.n % 4: return
        best = None
        for i, r in enumerate(m.ranges):
            if 0.35 < r < 2.0 and (best is None or r < best[0]):
                best = (r, m.angle_min + i * m.angle_increment)
        if best:
            print(f"closest object: {best[0]:.2f} m at {math.degrees(best[1]):+6.0f} deg", flush=True)
        else:
            print("nothing between 0.35 and 2 m", flush=True)
rclpy.init(); rclpy.spin(A())

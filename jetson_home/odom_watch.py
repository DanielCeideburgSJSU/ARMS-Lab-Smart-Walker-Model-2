import math, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
class W(Node):
    def __init__(self):
        super().__init__("odom_watch"); self.k = 0
        self.create_subscription(Odometry, "odom", self.cb, 10)
        print("Waiting for /odom ... (is wheel_odometry running?)", flush=True)
    def cb(self, m):
        self.k += 1
        if self.k % 10: return
        p = m.pose.pose.position; q = m.pose.pose.orientation
        yaw = math.degrees(2 * math.atan2(q.z, q.w))
        print(f"forward x {p.x:+6.3f} m   sideways y {p.y:+6.3f} m   straight-line {math.hypot(p.x, p.y):5.3f} m   heading {yaw:+5.1f} deg", flush=True)
rclpy.init(); rclpy.spin(W())

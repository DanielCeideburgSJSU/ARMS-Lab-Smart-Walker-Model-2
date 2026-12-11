import math, time, rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
TURNS, SPEED, COAST = 2, 1.0, 0.45     # stop early by the measured coast-down
rclpy.init(); n = Node("turns_check")
pl = n.create_publisher(Float64, "left_wheel_velocity", 10)
pr = n.create_publisher(Float64, "right_wheel_velocity", 10)
last = {}
n.create_subscription(JointState, "encoder_data", lambda m: last.update(pos=list(m.position[:2]), tach=list(m.effort[:2])), 10)
def pub(v):
    pl.publish(Float64(data=v)); pr.publish(Float64(data=v)); rclpy.spin_once(n, timeout_sec=0.05)
t = time.time()
while time.time() - t < 10 and "pos" not in last: pub(0.0)
if "pos" not in last: raise SystemExit("NO /encoder_data")
p0, t0 = last["pos"], last["tach"]
target = TURNS * 2 * math.pi
print(f"Turning both wheels {TURNS} full turns by the encoder count. Mark the tape positions NOW.", flush=True)
t = time.time()
while min(last["pos"][0] - p0[0], last["pos"][1] - p0[1]) < target - COAST and time.time() - t < 60:
    pub(SPEED)
t = time.time()
while time.time() - t < 3: pub(0.0)
d = [last["pos"][i] - p0[i] for i in range(2)]; dt = [last["tach"][i] - t0[i] for i in range(2)]
print("\n===== TURNS CHECK (send me everything below) =====")
print(f"encoder says: L {d[0]/(2*math.pi):.3f} turns   R {d[1]/(2*math.pi):.3f} turns")
print(f"raw tach:     L {dt[0]:+.0f}   R {dt[1]:+.0f}")
print("Now look at the tape marks: back at the start? Or short / past it, and by how much?")

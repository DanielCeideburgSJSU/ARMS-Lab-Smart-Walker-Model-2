import math, time, rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
SPEED = 1.0                      # rad/s at the wheel
RUN = 2 * math.pi / SPEED        # exactly one wheel turn
rclpy.init()
n = Node("encoder_check")
pl = n.create_publisher(Float64, "left_wheel_velocity", 10)
pr = n.create_publisher(Float64, "right_wheel_velocity", 10)
last = {}
def cb(m):
    last["pos"] = list(m.position[:2]); last["vel"] = list(m.velocity[:2]); last["tach"] = list(m.effort[:2])
n.create_subscription(JointState, "encoder_data", cb, 10)
def spin(sec, cmd, vels=None):
    end = time.time() + sec
    while time.time() < end:
        pl.publish(Float64(data=cmd)); pr.publish(Float64(data=cmd))
        rclpy.spin_once(n, timeout_sec=0.05)
        if vels is not None and "vel" in last:
            vels.append(last["vel"])
print("Waiting for encoder data...")
spin(2.0, 0.0)
if "pos" not in last:
    raise SystemExit("NO /encoder_data - is the motor board connected?")
p0 = last["pos"]; t0 = last.get("tach", [])
print(f"Start positions  L {p0[0]:+.3f}  R {p0[1]:+.3f}")
print(f"Spinning BOTH wheels forward at {SPEED} rad/s for {RUN:.1f} s = ONE full wheel turn. Watch the tape marks!")
spin(0.8, SPEED)                 # let it get up to speed (not counted)
vels = []
spin(RUN - 0.8, SPEED, vels)
spin(2.5, 0.0)                   # stop and settle
p1 = last["pos"]; t1 = last.get("tach", [])
dl, dr = p1[0] - p0[0], p1[1] - p0[1]
avl = sum(v[0] for v in vels) / max(1, len(vels)); avr = sum(v[1] for v in vels) / max(1, len(vels))
print("\n===== ENCODER CHECK (send me everything below) =====")
print(f"commanded: {SPEED:.2f} rad/s for {RUN:.2f} s (one turn = 6.28 rad, plus a little ramp)")
print(f"position change   L {dl:+.3f}   R {dr:+.3f}")
print(f"avg velocity seen L {avl:+.3f}   R {avr:+.3f} rad/s")
if len(t0) == 2 and len(t1) == 2:
    print(f"raw tach change  L {t1[0]-t0[0]:+.0f}   R {t1[1]-t0[1]:+.0f} counts")

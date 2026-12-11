import time, csv, os, sys
import rclpy
from rclpy.node import Node
from walker_interfaces.msg import HandleForces
SIGN = [1, -1, 1, -1]
STEPS = [("HANDS OFF", 4), ("REST both arms, stay still", 6),
         ("LEAN FORWARD gently", 5), ("REST", 5), ("LEAN FORWARD hard", 5), ("REST", 5),
         ("PULL BACK gently", 5), ("REST", 5), ("PULL BACK hard", 5), ("REST", 5),
         ("PRESS DOWN harder, no lean", 5), ("REST", 5),
         ("SHIFT weight to RIGHT arm", 5), ("REST", 5),
         ("SHIFT weight to LEFT arm", 5), ("HANDS OFF", 4)]
rclpy.init()
node = Node("lean_test")
latest = [None]
node.create_subscription(HandleForces, "force_reading",
                         lambda m: latest.__setitem__(0, [s * x for s, x in zip(SIGN, m.data)]), 10)
path = os.path.expanduser("~/lean_test.csv")
rows = []
print("Starting in 3 s. Follow the instructions on screen.")
time.sleep(3)
t0 = time.time()
for name, dur in STEPS:
    print("\a\n>>> " + name + "  (" + str(dur) + " s)")
    end = time.time() + dur
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
        if latest[0] is not None:
            rows.append([round(time.time() - t0, 3), name] + list(latest[0]))
            latest[0] = None
if not rows:
    sys.exit("NO DATA - are the agents running and did you press EN?")
with open(path, "w") as fh:
    w = csv.writer(fh); w.writerow(["t", "step", "LH", "LV", "RH", "RV"]); w.writerows(rows)
zero = [sum(r[i] for r in rows if r[1] == "HANDS OFF") / max(1, sum(r[1] == "HANDS OFF" for r in rows)) for i in range(2, 6)]
print("\n===== SUMMARY (copy everything below and send it) =====")
print("%-28s %7s %7s %7s %7s %8s %8s" % ("step", "LH", "LV", "RH", "RV", "LH+RH", "LV+RV"))
start = 0
for k, (name, dur) in enumerate(STEPS):
    seg = [r for r in rows if r[0] >= start + 1.5 and r[0] < start + dur]
    start += dur
    if not seg:
        continue
    a = [sum(r[i] for r in seg) / len(seg) - zero[i - 2] for i in range(2, 6)]
    print("%-28s %7.1f %7.1f %7.1f %7.1f %8.1f %8.1f" % (name[:28], a[0], a[1], a[2], a[3], a[0] + a[2], a[1] + a[3]))
print("Raw data saved to", path)

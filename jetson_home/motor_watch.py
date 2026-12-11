import os, time, csv, rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float32MultiArray
from sensor_msgs.msg import JointState
FAULTS = ["none", "OVER VOLTAGE", "UNDER VOLTAGE", "DRIVER FAULT", "MOTOR OVERCURRENT", "MOSFET OVERTEMP",
          "MOTOR OVERTEMP", "GATE DRV OVERVOLT", "GATE DRV UNDERVOLT", "MCU UNDERVOLT", "WATCHDOG RESET",
          "ENCODER SPI", "ENCODER LOW", "ENCODER HIGH", "FLASH", "CURRENT SENSOR 1", "CURRENT SENSOR 2",
          "CURRENT SENSOR 3", "UNBALANCED CURRENTS"]
S = {"cmd": [0.0, 0.0], "vel": [0.0, 0.0], "pos": [0.0, 0.0], "dbg": [0.0] * 6}
rclpy.init(); n = Node("motor_watch")
n.create_subscription(Float64, "left_wheel_velocity", lambda m: S["cmd"].__setitem__(0, m.data), 10)
n.create_subscription(Float64, "right_wheel_velocity", lambda m: S["cmd"].__setitem__(1, m.data), 10)
n.create_subscription(JointState, "encoder_data", lambda m: (S.__setitem__("vel", list(m.velocity[:2])), S.__setitem__("pos", list(m.position[:2]))), 10)
n.create_subscription(Float32MultiArray, "debug_info", lambda m: S.__setitem__("dbg", list(m.data[:6])), 10)
path = os.path.expanduser("~/motor_log.csv")
f = open(path, "w", newline=""); w = csv.writer(f)
w.writerow(["t", "cmd_L", "cmd_R", "vel_L", "vel_R", "pos_L", "pos_R", "motorA_L", "motorA_R", "inA_L", "inA_R", "fault_L", "fault_R"])
t0 = time.time(); last_print = 0; peak = [0.0, 0.0]; prev_pos = None; prev_t = None
print("Logging to", path, "- drive the walker; Ctrl+C to stop.  (one line every 0.25 s)")
print("  time | command L / R rad/s | actual L / R | motor amps L / R | faults / warnings")
try:
    while True:
        rclpy.spin_once(n, timeout_sec=0.02)
        now = time.time()
        d = S["dbg"]
        w.writerow([round(now - t0, 3)] + [round(x, 4) for x in S["cmd"] + S["vel"] + S["pos"] + d])
        peak = [max(peak[0], abs(d[0])), max(peak[1], abs(d[1]))]
        if now - last_print >= 0.25:
            act = [0.0, 0.0]
            if prev_pos is not None and now > prev_t:
                act = [(S["pos"][i] - prev_pos[i]) / (now - prev_t) for i in range(2)]
            prev_pos, prev_t = list(S["pos"]), now
            warn = []
            for i, side in enumerate("LR"):
                fc = int(d[4 + i])
                if fc:
                    warn.append(f"{side} FAULT: {FAULTS[fc] if fc < len(FAULTS) else fc}")
                if abs(S["cmd"][i]) > 0.3 and abs(act[i]) < 0.1:
                    warn.append(f"{side} STALLED (commanded but not turning)")
            print(f"{now - t0:6.1f} | {S['cmd'][0]:+5.2f} / {S['cmd'][1]:+5.2f}       | {act[0]:+5.2f} / {act[1]:+5.2f} | "
                  f"{d[0]:+6.2f} / {d[1]:+6.2f}    | {'; '.join(warn)}", flush=True)
            last_print = now
except KeyboardInterrupt:
    pass
f.close()
print(f"\nPeak motor current L {peak[0]:.1f} A, R {peak[1]:.1f} A. Log saved to {path} - attach it in the chat.")

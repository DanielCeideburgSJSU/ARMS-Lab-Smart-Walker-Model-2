import os, sys
D = os.path.expanduser(os.environ.get("FW", "~/ros2_walker/src/esp32_code/esp32_motor_control_v2"))
def rd(rel): return open(os.path.join(D, rel)).read()
h, c, m = rd("include/UARTMotorFunctions.h"), rd("src/UARTMotorFunctions.cpp"), rd("src/main.cpp")
if "motor_current" in h: sys.exit("ALREADY PATCHED")
a = "  int32_t tach;     // raw tachometer count from COMM_GET_VALUES (diagnostics)\n"
if h.count(a) != 1: sys.exit("pattern not found in header (is patch_tach applied?) - NOTHING CHANGED")
h = h.replace(a, a + "  float motor_current;   // A (diagnostics)\n  float input_current;   // A (diagnostics)\n  uint8_t fault;         // driver fault code, 0 = none\n")
b = "    (void)motor_pos;   // pid_pos saturates after ~6 turns - use the tachometer instead\n"
if c.count(b) != 1 or c.count(".tach = tach;") != 2: sys.exit("pattern not found in UARTMotorFunctions.cpp - NOTHING CHANGED")
c = c.replace(b, b + "    int32_t i_mot = ((uint32_t)command[7] << 24) | ((uint32_t)command[8] << 16) | ((uint32_t)command[9] << 8) | command[10];\n"
                     "    int32_t i_in  = ((uint32_t)command[11] << 24) | ((uint32_t)command[12] << 16) | ((uint32_t)command[13] << 8) | command[14];\n"
                     "    uint8_t fault = command[55];\n")
out = []
for line in c.split("\n"):
    out.append(line)
    if ".tach = tach;" in line:
        ind = line[:len(line) - len(line.lstrip())]
        out += [ind + "params->encoder_data[motor_idx].motor_current = (float)i_mot / 100.0f;",
                ind + "params->encoder_data[motor_idx].input_current = (float)i_in / 100.0f;",
                ind + "params->encoder_data[motor_idx].fault = fault;"]
c = "\n".join(out)
e = "  encoder_msg.effort.data[1] = (double)encoder_data[1].tach;\n"
if m.count(e) != 1: sys.exit("pattern not found in main.cpp - NOTHING CHANGED")
m = m.replace(e, e + """  // diagnostics on /debug_info: [motor A L, motor A R, input A L, input A R, fault L, fault R]
  debug_msg.data.data[0] = encoder_data[0].motor_current;
  debug_msg.data.data[1] = encoder_data[1].motor_current;
  debug_msg.data.data[2] = encoder_data[0].input_current;
  debug_msg.data.data[3] = encoder_data[1].input_current;
  debug_msg.data.data[4] = (float)encoder_data[0].fault;
  debug_msg.data.data[5] = (float)encoder_data[1].fault;
  debug_msg.data.size = 6;
  RCSOFTCHECK(rcl_publish(&debug_pub, &debug_msg, NULL));
""")
for rel, s in (("include/UARTMotorFunctions.h", h), ("src/UARTMotorFunctions.cpp", c), ("src/main.cpp", m)):
    open(os.path.join(D, rel), "w").write(s)
print("PATCHED OK - now flash the motor board")

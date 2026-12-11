import os, sys
D = os.path.expanduser(os.environ.get("FW", "~/ros2_walker/src/esp32_code/esp32_motor_control_v2"))
def edit(rel, pairs):
    p = os.path.join(D, rel); s = open(p).read()
    for old, new in pairs:
        if s.count(old) != 1:
            sys.exit(f"pattern not found in {rel}: {old.strip().splitlines()[0]}  -- NOTHING CHANGED")
        s = s.replace(old, new)
    return p, s
h = os.path.join(D, "include/UARTMotorFunctions.h")
if "tach" in open(h).read():
    sys.exit("ALREADY PATCHED")
out = []
out.append(edit("include/UARTMotorFunctions.h", [(
"""typedef struct {
  float position;
  float velocity;
} MotorEncoder;""",
"""typedef struct {
  float position;
  float velocity;
  int32_t tach;     // raw tachometer count from COMM_GET_VALUES (diagnostics)
} MotorEncoder;""")]))
out.append(edit("include/MotorSerialDefinitions.h", [(
"const float RAD_TO_ERPM = 1344.0f * 60.0f / 2.0f / 3.14159265f;",
"""const float RAD_TO_ERPM = 1344.0f * 60.0f / 2.0f / 3.14159265f;
// 2026-10-21: wheel position now comes from the tachometer (the pid_pos field
// saturates after ~6 wheel turns: -2147483648 microdegrees = -37.48 rad).
// Tachometer = 6 counts per electrical revolution x 1344 electrical revs per
// wheel turn. Verify with encoder_check.py (one wheel turn should read ~6.3 rad).
const float TACH_PER_RAD = 6.0f * 1344.0f / 2.0f / 3.14159265f;""")]))
out.append(edit("src/UARTMotorFunctions.cpp", [(
"""    // Convert raw position (microdegrees, /1000000) to radians
    float pos_rad    = (float)motor_pos / 1000000.0f * 3.14159f / 180.0f;
    float speed_rads = sign * (float)motor_speed / RAD_TO_ERPM;
""",
"""    int32_t tach        = ((uint32_t)command[47] << 24) | ((uint32_t)command[48] << 16) | ((uint32_t)command[49] << 8) | command[50];
    (void)motor_pos;   // pid_pos saturates after ~6 turns - use the tachometer instead
    // Wheel angle from the tachometer, same sign convention as the speed (forward = +)
    float pos_rad    = sign * (float)tach / TACH_PER_RAD;
    float speed_rads = sign * (float)motor_speed / RAD_TO_ERPM;
"""), (
"""        params->encoder_data[motor_idx].position = pos_rad;
        params->encoder_data[motor_idx].velocity = speed_rads;
        params->encoder_time = rmw_uros_epoch_nanos();
        xSemaphoreGive(params->mutex);""",
"""        params->encoder_data[motor_idx].position = pos_rad;
        params->encoder_data[motor_idx].velocity = speed_rads;
        params->encoder_data[motor_idx].tach = tach;
        params->encoder_time = rmw_uros_epoch_nanos();
        xSemaphoreGive(params->mutex);"""), (
"""      params->encoder_data[motor_idx].position = pos_rad;
      params->encoder_data[motor_idx].velocity = speed_rads;
      params->encoder_time = rmw_uros_epoch_nanos();
    }""",
"""      params->encoder_data[motor_idx].position = pos_rad;
      params->encoder_data[motor_idx].velocity = speed_rads;
      params->encoder_data[motor_idx].tach = tach;
      params->encoder_time = rmw_uros_epoch_nanos();
    }""")]))
out.append(edit("src/main.cpp", [(
"  rosidl_runtime_c__double__Sequence__init(&encoder_msg.effort, 0);",
"  rosidl_runtime_c__double__Sequence__init(&encoder_msg.effort, 2);   // raw tachometer counts (diagnostics)"), (
"""  encoder_msg.velocity.data[1] = (double)encoder_data[1].velocity;

  int64_t latest_time""",
"""  encoder_msg.velocity.data[1] = (double)encoder_data[1].velocity;
  encoder_msg.effort.data[0] = (double)encoder_data[0].tach;
  encoder_msg.effort.data[1] = (double)encoder_data[1].tach;

  int64_t latest_time""")]))
for p, s in out:
    open(p, "w").write(s)
print("PATCHED OK - now flash the motor board")

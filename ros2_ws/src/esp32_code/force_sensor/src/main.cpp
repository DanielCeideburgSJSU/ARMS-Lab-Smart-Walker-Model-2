#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <walker_interfaces/msg/handle_forces.h>

#include "HX711.h"

// 2026-10-02: AUTO-RECONNECT -- no more pressing EN. The board tares at
// power-up, then waits for the micro-ROS agent, connects when it appears,
// and reconnects by itself if the agent is restarted or the USB link drops.

// --- micro-ROS entities ---
rcl_publisher_t force_pub;
walker_interfaces__msg__HandleForces force_msg;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

bool support_ok = false;
bool node_ok = false;
bool executor_ok = false;
bool timer_ok = false;

enum AgentState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
AgentState state = WAITING_AGENT;
uint32_t last_ping_ms = 0;
int failed_pings = 0;
const uint32_t PING_PERIOD_MS = 500;
const int PING_TIMEOUT_MS = 50;
const int MAX_FAILED_PINGS = 3;

#define N_SENSORS 4

// --- PIN MAPPING (bench-verified 2026-09-28) ---
// Channel order everywhere: [LH, LV, RH, RV]
const int DT_LH = 26; const int SCK_LH = 25; // Left handle, horizontal
const int DT_LV = 27; const int SCK_LV = 14; // Left handle, vertical
const int DT_RH = 32; const int SCK_RH = 13; // Right handle, horizontal
const int DT_RV = 23; const int SCK_RV = 19; // Right handle, vertical

const int DT_PINS[N_SENSORS]  = {DT_LH, DT_LV, DT_RH, DT_RV};
const int SCK_PINS[N_SENSORS] = {SCK_LH, SCK_LV, SCK_RH, SCK_RV};
HX711 scales[N_SENSORS];

// --- CALIBRATION: HX711 counts per Newton ---
// LV/RV: 10 lb dumbbell calibration (2026-09-28). LH/RH: estimate (same cell model).
// Pushing DOWN reads NEGATIVE on LV/RV; corrected by SIGN in calibration.py.
const float COUNTS_PER_N[N_SENSORS] = {
  1742.1f,  // LH (calibrated 2026-10-22, 10 lb off-walker)
  2221.3f,  // LV (calibrated)
  4629.7f,  // RH (calibrated 2026-10-22, 10 lb off-walker)
  2359.8f   // RV (calibrated)
};

const int TARE_SAMPLES = 20;          // keep handles EMPTY at power-up
const unsigned long TARE_TIMEOUT_MS = 5000;
const unsigned int PUBLISH_INTERVAL_MS = 20; // 50 Hz

float latest_n[N_SENSORS] = {0, 0, 0, 0};

#define RCRETURN(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { return false; } }
#define RCSOFTCHECK(fn) { rcl_ret_t rc = fn; (void)rc; }

bool isGlitch(long v) {
  return v == 0 || v == -8388608 || v == 8388607;
}

void tareAll() {
  double sum[N_SENSORS] = {0, 0, 0, 0};
  int n[N_SENSORS] = {0, 0, 0, 0};
  unsigned long t0 = millis();
  while (millis() - t0 < TARE_TIMEOUT_MS) {
    bool done = true;
    for (int i = 0; i < N_SENSORS; i++) {
      if (n[i] >= TARE_SAMPLES) continue;
      done = false;
      if (scales[i].is_ready()) {
        long v = scales[i].read();
        if (!isGlitch(v)) { sum[i] += v; n[i]++; }
      }
    }
    if (done) break;
    delay(2);
  }
  for (int i = 0; i < N_SENSORS; i++) {
    if (n[i] > 0) scales[i].set_offset((long)(sum[i] / n[i]));
  }
}

void readSensors() {
  for (int i = 0; i < N_SENSORS; i++) {
    if (scales[i].is_ready()) {
      long v = scales[i].read();
      if (!isGlitch(v)) {
        latest_n[i] = -(float)(v - scales[i].get_offset()) / COUNTS_PER_N[i];  // sign matches pre-2026-10-21 firmware
      }
    }
  }
}

void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
  (void)last_call_time;
  if (timer == NULL) return;
  for (int i = 0; i < N_SENSORS; i++) {
    force_msg.data[i] = latest_n[i];
  }
  RCSOFTCHECK(rcl_publish(&force_pub, &force_msg, NULL));
}

bool create_entities() {
  allocator = rcl_get_default_allocator();

  RCRETURN(rclc_support_init(&support, 0, NULL, &allocator));
  support_ok = true;

  RCRETURN(rclc_node_init_default(&node, "force_sensor_node", "", &support));
  node_ok = true;

  RCRETURN(rclc_publisher_init_default(
    &force_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(walker_interfaces, msg, HandleForces),
    "force_reading"));

  RCRETURN(rclc_timer_init_default(
    &timer, &support, RCL_MS_TO_NS(PUBLISH_INTERVAL_MS), timer_callback));
  timer_ok = true;

  executor = rclc_executor_get_zero_initialized_executor();
  RCRETURN(rclc_executor_init(&executor, &support.context, 1, &allocator));
  executor_ok = true;
  RCRETURN(rclc_executor_add_timer(&executor, &timer));
  return true;
}

void destroy_entities() {
  if (support_ok) {
    rmw_context_t * rmw_context = rcl_context_get_rmw_context(&support.context);
    (void) rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  }
  if (executor_ok) {
    RCSOFTCHECK(rclc_executor_fini(&executor));
  }
  if (timer_ok) {
    RCSOFTCHECK(rcl_timer_fini(&timer));
  }
  if (node_ok) {
    RCSOFTCHECK(rcl_publisher_fini(&force_pub, &node));
    RCSOFTCHECK(rcl_node_fini(&node));
  }
  if (support_ok) {
    RCSOFTCHECK(rclc_support_fini(&support));
  }
  executor_ok = false;
  timer_ok = false;
  node_ok = false;
  support_ok = false;

  node = rcl_get_zero_initialized_node();
  force_pub = rcl_get_zero_initialized_publisher();
  timer = rcl_get_zero_initialized_timer();
}

void updateConnection(uint32_t now) {
  switch (state) {
    case WAITING_AGENT:
      if (now - last_ping_ms >= PING_PERIOD_MS) {
        last_ping_ms = now;
        if (rmw_uros_ping_agent(PING_TIMEOUT_MS, 1) == RMW_RET_OK) {
          state = AGENT_AVAILABLE;
        }
      }
      break;
    case AGENT_AVAILABLE:
      if (create_entities()) {
        state = AGENT_CONNECTED;
        failed_pings = 0;
        last_ping_ms = now;
      } else {
        destroy_entities();
        state = WAITING_AGENT;
      }
      break;
    case AGENT_CONNECTED:
      if (now - last_ping_ms >= PING_PERIOD_MS) {
        last_ping_ms = now;
        if (rmw_uros_ping_agent(PING_TIMEOUT_MS, 1) == RMW_RET_OK) {
          failed_pings = 0;
        } else if (++failed_pings >= MAX_FAILED_PINGS) {
          state = AGENT_DISCONNECTED;
        }
      }
      break;
    case AGENT_DISCONNECTED:
      destroy_entities();
      state = WAITING_AGENT;
      break;
  }
}

void setup() {
  Serial.begin(115200);
  set_microros_serial_transports(Serial);

  node = rcl_get_zero_initialized_node();
  force_pub = rcl_get_zero_initialized_publisher();
  timer = rcl_get_zero_initialized_timer();

  for (int i = 0; i < N_SENSORS; i++) {
    scales[i].begin(DT_PINS[i], SCK_PINS[i]);
  }
  delay(500);
  tareAll();
}

void loop() {
  readSensors();
  updateConnection(millis());
  if (state == AGENT_CONNECTED) {
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
  } else {
    delay(5);
  }
}

#include <Arduino.h>
#include "driver/uart.h"
#include "driver/gpio.h"
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/float64.h>
#include <std_msgs/msg/bool.h>
#include <sensor_msgs/msg/joint_state.h>
#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>

#include "MotorSerialDefinitions.h"
#include "UARTMotorFunctions.h"

// ---------------------------------------------------------------------------
// 2026-10-02 changes vs. the previous version:
//  * AUTO-RECONNECT: no more pressing EN. The board waits for the micro-ROS
//    agent, connects when it appears, and reconnects by itself if the agent
//    is restarted or the USB link drops.
//  * SAFETY: whenever the agent connection is lost, the motors are ramped to
//    zero and locked (shutDown = true), exactly like at power-up.
//  * COMMAND WATCHDOG: if no wheel-velocity command arrives for 500 ms, that
//    wheel's target goes to 0 (a crashed/frozen node can't leave it running).
//  * STOP BEFORE RELEASE: when locked, the firmware keeps commanding the
//    wheels down to 0 RPM first, then stops sending speed commands.
//  * LIGHT RAMP: small extra smoothing only. Since 2026-10-20 the main
//    speed-up / slow-down / pause-before-reversing shaping is done on the
//    Jetson (velocity_calculator.py), so a heavy ramp here would feel sluggish.
// ---------------------------------------------------------------------------

// Motor 1 (LEFT) pins
#define M1_TX_PIN 2
#define M1_RX_PIN 4

// Motor 2 (RIGHT) pins
#define M2_TX_PIN 17
#define M2_RX_PIN 16

#define RCRETURN(fn) { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) { return false; } }
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; (void)temp_rc; }

// ROS 2 entities
rcl_node_t node;
rclc_support_t support;
rcl_allocator_t allocator;
rclc_executor_t executor;

rcl_publisher_t encoder_pub;
sensor_msgs__msg__JointState encoder_msg;

rcl_publisher_t debug_pub;
std_msgs__msg__Float32MultiArray debug_msg;

rcl_subscription_t left_wheel_velocity_sub;
std_msgs__msg__Float64 left_wheel_velocity_msg;

rcl_subscription_t right_wheel_velocity_sub;
std_msgs__msg__Float64 right_wheel_velocity_msg;

rcl_subscription_t shutdown_sub;
std_msgs__msg__Bool shutdown_msg;

bool support_ok = false;
bool node_ok = false;
bool executor_ok = false;

// Connection state machine
enum AgentState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
AgentState state = WAITING_AGENT;
uint32_t last_ping_ms = 0;
int failed_pings = 0;
const uint32_t PING_PERIOD_WAITING_MS = 500;
const uint32_t PING_PERIOD_CONNECTED_MS = 500;
const int PING_TIMEOUT_MS = 50;
const int MAX_FAILED_PINGS = 3;

MotorEncoder encoder_data[2];

volatile bool encoder_updated = false;
SemaphoreHandle_t encoder_mutex = NULL;

static MotorTaskParams m1_params;
static MotorTaskParams m2_params;

float wheel_velocity[2] = {0, 0};
float current_wheel_velocity[2] = {0.0, 0.0};
float ramp_up = 0.25;    // per 50 ms step: light smoothing only (the Jetson shapes speed-up since 2026-10-20)
float ramp_down = 0.10;  // per 50 ms step: unchanged - keeps lock/disconnect stops gentle (no regen grinding)
// HOLD: when stopped, hold the wheels with the motor handbrake (fixed current, no windup)
const float HOLD_CURRENT_A = 3.0f;      // holding strength; motor amps
const uint32_t HOLD_DELAY_MS = 300;      // wheels must be stopped this long first
uint32_t hold_wait_start = 0;
bool holding = false;
int release_steps = 0;   // RELEASE: 50 ms steps of current = 0 after leaving the handbrake
// UNSTICK: free a motor that sits at high current while its wheel is meant to be slow
const float UNSTICK_AMPS = 10.0f;       // motor amps
const float UNSTICK_MAX_SPEED = 99.0f;  // BRAKE2: any speed   // rad/s - only when the wheel is meant to be slow
const int UNSTICK_STEPS = 8;             // x 50 ms = 0.5 s
int unstick_count[2] = {0, 0};
int unstick_release[2] = {0, 0};
bool shutDown = true;    // locked at power-up and after any disconnect
uint32_t last_cmd_ms[2] = {0, 0};
const uint32_t CMD_TIMEOUT_MS = 500;
uint32_t current = 0;
uint32_t prev_publish = 0;
uint32_t prev_command = 0;
bool publish_time = false;
bool command_time = false;

// AK80-64 output-shaft speed limit is +/-8.0 rad/s (CubeMars AK Series
// manual). 6.0 leaves margin and matches the controller's configured
// Max ERPM (80000 -> ~6.2 rad/s with RAD_TO_ERPM = 1344 factor).
const float MAX_WHEEL_VELOCITY_RAD_S = 6.0f;

static float clampVel(double v) {
  if (v > MAX_WHEEL_VELOCITY_RAD_S) return MAX_WHEEL_VELOCITY_RAD_S;
  if (v < -MAX_WHEEL_VELOCITY_RAD_S) return -MAX_WHEEL_VELOCITY_RAD_S;
  return (float)v;
}

void leftWheelVelocityCallback(const void * msgin) {
  const std_msgs__msg__Float64 * msg = (const std_msgs__msg__Float64 *)msgin;
  wheel_velocity[0] = clampVel(msg->data);
  last_cmd_ms[0] = millis();
}

void rightWheelVelocityCallback(const void * msgin) {
  const std_msgs__msg__Float64 * msg = (const std_msgs__msg__Float64 *)msgin;
  wheel_velocity[1] = clampVel(msg->data);
  last_cmd_ms[1] = millis();
}

void shutdownCallback(const void * msgin) {
  const std_msgs__msg__Bool * msg = (const std_msgs__msg__Bool *)msgin;
  shutDown = msg->data;
}

void setupUART(uart_port_t uart_num, int tx_pin, int rx_pin) {
  uart_config_t uart_config = {
    .baud_rate = 921600,
    .data_bits = UART_DATA_8_BITS,
    .parity    = UART_PARITY_DISABLE,
    .stop_bits = UART_STOP_BITS_1,
    .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    .source_clk = UART_SCLK_APB
  };

  uart_driver_install(uart_num, BUF_SIZE, BUF_SIZE, 0, NULL, 0);
  uart_param_config(uart_num, &uart_config);
  uart_set_pin(uart_num, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

// ---------------------------------------------------------------------------
// micro-ROS entity creation / teardown (called on every (re)connect)
// ---------------------------------------------------------------------------
bool create_entities() {
  allocator = rcl_get_default_allocator();

  RCRETURN(rclc_support_init(&support, 0, NULL, &allocator));
  support_ok = true;

  RCRETURN(rclc_node_init_default(&node, "micro_ros_arduino_node", "", &support));
  node_ok = true;

  RCRETURN(rclc_publisher_init_default(
    &encoder_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "encoder_data"));

  RCRETURN(rclc_publisher_init_default(
    &debug_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "debug_info"));

  RCRETURN(rclc_subscription_init_default(
    &left_wheel_velocity_sub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "left_wheel_velocity"));

  RCRETURN(rclc_subscription_init_default(
    &right_wheel_velocity_sub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "right_wheel_velocity"));

  RCRETURN(rclc_subscription_init_default(
    &shutdown_sub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "shutdown"));

  executor = rclc_executor_get_zero_initialized_executor();
  RCRETURN(rclc_executor_init(&executor, &support.context, 3, &allocator));
  executor_ok = true;
  RCRETURN(rclc_executor_add_subscription(&executor, &left_wheel_velocity_sub, &left_wheel_velocity_msg, &leftWheelVelocityCallback, ON_NEW_DATA));
  RCRETURN(rclc_executor_add_subscription(&executor, &right_wheel_velocity_sub, &right_wheel_velocity_msg, &rightWheelVelocityCallback, ON_NEW_DATA));
  RCRETURN(rclc_executor_add_subscription(&executor, &shutdown_sub, &shutdown_msg, &shutdownCallback, ON_NEW_DATA));

  rmw_uros_sync_session(1000);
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
  if (node_ok) {
    RCSOFTCHECK(rcl_publisher_fini(&encoder_pub, &node));
    RCSOFTCHECK(rcl_publisher_fini(&debug_pub, &node));
    RCSOFTCHECK(rcl_subscription_fini(&left_wheel_velocity_sub, &node));
    RCSOFTCHECK(rcl_subscription_fini(&right_wheel_velocity_sub, &node));
    RCSOFTCHECK(rcl_subscription_fini(&shutdown_sub, &node));
    RCSOFTCHECK(rcl_node_fini(&node));
  }
  if (support_ok) {
    RCSOFTCHECK(rclc_support_fini(&support));
  }
  executor_ok = false;
  node_ok = false;
  support_ok = false;

  // Fresh handles for the next connection attempt
  node = rcl_get_zero_initialized_node();
  encoder_pub = rcl_get_zero_initialized_publisher();
  debug_pub = rcl_get_zero_initialized_publisher();
  left_wheel_velocity_sub = rcl_get_zero_initialized_subscription();
  right_wheel_velocity_sub = rcl_get_zero_initialized_subscription();
  shutdown_sub = rcl_get_zero_initialized_subscription();
}

void updateConnection(uint32_t now) {
  switch (state) {
    case WAITING_AGENT:
      if (now - last_ping_ms >= PING_PERIOD_WAITING_MS) {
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
      if (now - last_ping_ms >= PING_PERIOD_CONNECTED_MS) {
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
  delay(500);

  // Messages are initialised ONCE and reused across reconnects.
  sensor_msgs__msg__JointState__init(&encoder_msg);
  rosidl_runtime_c__String__Sequence__init(&encoder_msg.name, 2);
  rosidl_runtime_c__String__assign(&encoder_msg.name.data[0], "left_wheel");
  rosidl_runtime_c__String__assign(&encoder_msg.name.data[1], "right_wheel");
  rosidl_runtime_c__double__Sequence__init(&encoder_msg.position, 2);
  rosidl_runtime_c__double__Sequence__init(&encoder_msg.velocity, 2);
  rosidl_runtime_c__double__Sequence__init(&encoder_msg.effort, 2);   // raw tachometer counts (diagnostics)

  std_msgs__msg__Float32MultiArray__init(&debug_msg);
  rosidl_runtime_c__float__Sequence__init(&debug_msg.data, 6);

  node = rcl_get_zero_initialized_node();
  encoder_pub = rcl_get_zero_initialized_publisher();
  debug_pub = rcl_get_zero_initialized_publisher();
  left_wheel_velocity_sub = rcl_get_zero_initialized_subscription();
  right_wheel_velocity_sub = rcl_get_zero_initialized_subscription();
  shutdown_sub = rcl_get_zero_initialized_subscription();

  // Motor UARTs + feedback tasks run regardless of the ROS connection.
  setupUART(UART_NUM_1, M1_TX_PIN, M1_RX_PIN);
  setupUART(UART_NUM_2, M2_TX_PIN, M2_RX_PIN);

  encoder_mutex = xSemaphoreCreateMutex();

  m1_params.uart_num = UART_NUM_1;
  m1_params.encoder_data = encoder_data;
  m1_params.updated_flag = &encoder_updated;
  m1_params.mutex = encoder_mutex;
  m1_params.encoder_time = 0;

  m2_params.uart_num = UART_NUM_2;
  m2_params.encoder_data = encoder_data;
  m2_params.updated_flag = &encoder_updated;
  m2_params.mutex = encoder_mutex;
  m2_params.encoder_time = 0;

  xTaskCreatePinnedToCore(motorFeedbackTask, "Motor1Feedback", 4096, (void*)&m1_params, 1, NULL, 1);
  xTaskCreatePinnedToCore(motorFeedbackTask, "Motor2Feedback", 4096, (void*)&m2_params, 1, NULL, 1);
}

void publishEncoders() {
  encoder_msg.position.data[0] = (double)encoder_data[0].position;
  encoder_msg.velocity.data[0] = (double)encoder_data[0].velocity;
  encoder_msg.position.data[1] = (double)encoder_data[1].position;
  encoder_msg.velocity.data[1] = (double)encoder_data[1].velocity;
  encoder_msg.effort.data[0] = (double)encoder_data[0].tach;
  encoder_msg.effort.data[1] = (double)encoder_data[1].tach;
  // diagnostics on /debug_info: [motor A L, motor A R, input A L, input A R, fault L, fault R]
  debug_msg.data.data[0] = encoder_data[0].motor_current;
  debug_msg.data.data[1] = encoder_data[1].motor_current;
  debug_msg.data.data[2] = encoder_data[0].input_current;
  debug_msg.data.data[3] = encoder_data[1].input_current;
  debug_msg.data.data[4] = (float)encoder_data[0].fault;
  debug_msg.data.data[5] = (float)encoder_data[1].fault;
  debug_msg.data.size = 6;
  RCSOFTCHECK(rcl_publish(&debug_pub, &debug_msg, NULL));

  int64_t latest_time = (m1_params.encoder_time > m2_params.encoder_time) ? m1_params.encoder_time : m2_params.encoder_time;
  encoder_msg.header.stamp.sec = (int32_t)(latest_time / 1000000000);
  encoder_msg.header.stamp.nanosec = (uint32_t)(latest_time % 1000000000);

  RCSOFTCHECK(rcl_publish(&encoder_pub, &encoder_msg, NULL));
}

void loop() {
  current = millis();

  updateConnection(current);
  bool connected = (state == AGENT_CONNECTED);

  // SAFETY: no agent connection -> lock and target zero.
  if (!connected) {
    shutDown = true;
  }
  // SAFETY: stale commands -> that wheel targets zero.
  for (int i = 0; i < 2; i++) {
    if (current - last_cmd_ms[i] > CMD_TIMEOUT_MS) {
      wheel_velocity[i] = 0.0f;
    }
  }
  if (shutDown) {
    wheel_velocity[0] = 0.0f;
    wheel_velocity[1] = 0.0f;
  }

  if (current - prev_publish >= 20) {
    prev_publish = current;
    publish_time = true;
  }
  if (current - prev_command >= 50) {
    prev_command = current;
    command_time = true;
  }

  if (publish_time) {
    publish_time = false;
    if (connected && encoder_updated) {
      if (encoder_mutex != NULL) {
        if (xSemaphoreTake(encoder_mutex, (TickType_t)5) == pdTRUE) {
          publishEncoders();
          xSemaphoreGive(encoder_mutex);
        }
      } else {
        publishEncoders();
      }
      encoder_updated = false;
    }
  }

  if (command_time) {
    command_time = false;

    // Light smoothing (main shaping happens on the Jetson).
    for (int i = 0; i < 2; i++) {
      bool speeding_up = fabsf(wheel_velocity[i]) > fabsf(current_wheel_velocity[i]);
      float a = speeding_up ? ramp_up : ramp_down;
      current_wheel_velocity[i] = (1 - a) * current_wheel_velocity[i] + a * wheel_velocity[i];
    }

    // HOLD: both targets zero and the ramp nearly finished -> after HOLD_DELAY_MS, hold
    bool stopped_now = fabsf(wheel_velocity[0]) < 0.01f && fabsf(wheel_velocity[1]) < 0.01f &&
                       fabsf(current_wheel_velocity[0]) < 0.03f && fabsf(current_wheel_velocity[1]) < 0.03f;
    if (!stopped_now) hold_wait_start = current;
    bool was_holding = holding;
    holding = stopped_now && (current - hold_wait_start >= HOLD_DELAY_MS);
    if (was_holding && !holding) release_steps = 2;   // RELEASE: 100 ms clean hand-over
    if (holding) { current_wheel_velocity[0] = 0.0f; current_wheel_velocity[1] = 0.0f; }
    bool still_moving = fabsf(current_wheel_velocity[0]) > 0.01f || fabsf(current_wheel_velocity[1]) > 0.01f;
    if (!shutDown || still_moving) {
      // When locked, keep commanding the ramp down to 0 before releasing.
      if (holding) {
        // HOLD: stopped -> handbrake, and the speed loop starts fresh on the next push
        current_wheel_velocity[0] = 0.0f;
        current_wheel_velocity[1] = 0.0f;
        sendCommand(UART_NUM_1, COMM_SET_CURRENT, 0);   // FREE: wheels roll freely when stopped
        sendCommand(UART_NUM_2, COMM_SET_CURRENT, 0);   // FREE: wheels roll freely when stopped
      } else if (release_steps > 0) {
        // RELEASE: drop the handbrake cleanly, then speed control starts fresh
        release_steps--;
        current_wheel_velocity[0] = 0.0f;
        current_wheel_velocity[1] = 0.0f;
        sendCommand(UART_NUM_1, COMM_SET_CURRENT, 0);
        sendCommand(UART_NUM_2, COMM_SET_CURRENT, 0);
      } else {
        // UNSTICK: per motor, high current while meant to be slow for 0.5 s -> release 150 ms
        const uart_port_t ports[2] = {UART_NUM_1, UART_NUM_2};
        for (int i = 0; i < 2; i++) {
          float amps = fabsf(encoder_data[i].motor_current);
          if (unstick_release[i] == 0 && amps > UNSTICK_AMPS && fabsf(current_wheel_velocity[i]) < UNSTICK_MAX_SPEED) {
            if (++unstick_count[i] >= UNSTICK_STEPS) { unstick_release[i] = 3; unstick_count[i] = 0; }
          } else {
            unstick_count[i] = 0;
          }
          if (unstick_release[i] > 0) {
            unstick_release[i]--;
            current_wheel_velocity[i] = 0.0f;   // restart gently from zero
            sendCommand(ports[i], COMM_SET_CURRENT, 0);
          } else {
            int32_t erpm = (int32_t)(current_wheel_velocity[i] * RAD_TO_ERPM);
            if (i == 1) erpm = -erpm;   // right motor is mirrored
            sendCommand(ports[i], COMM_SET_RPM, erpm);
          }
        }
      }
    } else {
      current_wheel_velocity[0] = 0.0f;
      current_wheel_velocity[1] = 0.0f;
    }
    sendCommand(UART_NUM_1, COMM_GET_VALUES, 0);
    sendCommand(UART_NUM_2, COMM_GET_VALUES, 0);
  }

  if (connected) {
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
  } else {
    delay(5);
  }
}

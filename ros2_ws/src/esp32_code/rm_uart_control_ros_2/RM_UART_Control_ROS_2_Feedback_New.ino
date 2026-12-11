#include "driver/uart.h"
#include "driver/gpio.h"
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/float64.h>
#include <std_msgs/msg/bool.h>
#include <sensor_msgs/msg/joint_state.h>
// If you have the custom message library generated for micro-ROS, uncomment and use it
// #include <control_system/msg/cube_mars_encoder.h>

#include "MotorSerialDefinitions.h"
#include "UARTMotorFunctions.h"
#include <Arduino.h>

#define UART1_PORT UART_NUM_1
#define UART2_PORT UART_NUM_2

// Motor 1 pins
#define M1_TX_PIN 2
#define M1_RX_PIN 4

// Motor 2 pins
#define M2_TX_PIN 17
#define M2_RX_PIN 16

#define BUF_SIZE 256
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

uint8_t buf[BUF_SIZE];


// ROS 2 Entities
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


float encoder_data[6]; // Array to hold encoder data
float debug_data[6];

volatile bool encoder_updated = false; // signalled by feedback tasks
SemaphoreHandle_t encoder_mutex = NULL;

static MotorTaskParams m1_params;
static MotorTaskParams m2_params;

float wheel_velocity[2] = {0,0};
float current_wheel_velocity[2] = {0.0,0.0};
float ramp_rate = 0.1; // Increment rate
bool shutDown = true;
uint32_t current = 0;
uint32_t prev_publish = 0;
uint32_t prev_command = 0;
bool publish_time = false;
bool command_time = false;

void error_loop(){
  while(1){
    // Blink LED or log error if possible
    delay(100);
  }
}

void leftWheelVelocityCallback(const void * msgin) {
    const std_msgs__msg__Float64 * msg = (const std_msgs__msg__Float64 *)msgin;
    if (msg->data > 10) {
        wheel_velocity[0] = 10;
    } else if (msg->data < -10) {
        wheel_velocity[0] = -10;
    } else {
        wheel_velocity[0] = msg->data;
    }
}

void rightWheelVelocityCallback(const void * msgin) {
    const std_msgs__msg__Float64 * msg = (const std_msgs__msg__Float64 *)msgin;
    if (msg->data > 10) {
        wheel_velocity[1] = 10;
    } else if (msg->data < -10) {
        wheel_velocity[1] = -10;
    } else {
        wheel_velocity[1] = msg->data;
    }
}

void shutdownCallback(const void * msgin)
{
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

void setup() {
  Serial.begin(115200); // Higher baudrate for ROS 2 Serial transport usually
  set_microros_transports();
  delay(2000);

  allocator = rcl_get_default_allocator();

  // Create init_options
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

  // Create node
  RCCHECK(rclc_node_init_default(&node, "micro_ros_arduino_node", "", &support));

  // Create publishers
  RCCHECK(rclc_publisher_init_default(
    &encoder_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    "encoder_data"));

  RCCHECK(rclc_publisher_init_default(
    &debug_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "debug_info"));

  // Create subscribers
  RCCHECK(rclc_subscription_init_default(
    &left_wheel_velocity_sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64),
    "left_wheel_velocity"));

  RCCHECK(rclc_subscription_init_default(
    &right_wheel_velocity_sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64),
    "right_wheel_velocity"));

  RCCHECK(rclc_subscription_init_default(
    &shutdown_sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
    "shutdown"));

  // Create executor
  RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator)); // 3 handles = 3 subs
  RCCHECK(rclc_executor_add_subscription(&executor, &left_wheel_velocity_sub, &left_wheel_velocity_msg, &leftWheelVelocityCallback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &right_wheel_velocity_sub, &right_wheel_velocity_msg, &rightWheelVelocityCallback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &shutdown_sub, &shutdown_msg, &shutdownCallback, ON_NEW_DATA));

  // Initialize messages
  // Encoder message (JointState) initialization
  static double pos_mem[2];
  static double vel_mem[2];
  static rosidl_runtime_c__String name_mem[2];
  // Ensure we allocate strings properly. In micro-ROS/C, this is manual.
  // For simplicity, we just point to static buffers or use init functions if available.
  // JointState has variable length arrays. We need to reserve memory.
  
  sensor_msgs__msg__JointState__init(&encoder_msg);
  rosidl_runtime_c__String__Sequence__init(&encoder_msg.name, 2);
  rosidl_runtime_c__String__assign(&encoder_msg.name.data[0], "left_wheel");
  rosidl_runtime_c__String__assign(&encoder_msg.name.data[1], "right_wheel");
  
  rosidl_runtime_c__double__Sequence__init(&encoder_msg.position, 2);
  rosidl_runtime_c__double__Sequence__init(&encoder_msg.velocity, 2);
  rosidl_runtime_c__double__Sequence__init(&encoder_msg.effort, 0); // No effort

  // Debug message initialization
  std_msgs__msg__Float32MultiArray__init(&debug_msg);
  rosidl_runtime_c__float__Sequence__init(&debug_msg.data, 6);
  debug_msg.data.data = debug_data; // Point to our global buffer (careful with capacity ownership, but init allocated it too? No, it mallocs. Better to copy TO it in loop)
  // Actually, init mallocs. We should use library functions to resize or valid pointers.
  // Let's rely on standard copy in loop.

  setupUART(UART1_PORT, M1_TX_PIN, M1_RX_PIN);
  setupUART(UART2_PORT, M2_TX_PIN, M2_RX_PIN);

  // create a mutex to protect encoder_data when tasks write into it
  encoder_mutex = xSemaphoreCreateMutex();

  // Allocate and initialize parameter structs for each task so they don't need globals

  m1_params.uart_num = UART1_PORT;
  m1_params.encoder_data = encoder_data;
  m1_params.updated_flag = &encoder_updated;
  m1_params.mutex = encoder_mutex;
  m1_params.encoder_time = 0; // Init time

  m2_params.uart_num = UART2_PORT;
  m2_params.encoder_data = encoder_data;
  m2_params.updated_flag = &encoder_updated;
  m2_params.mutex = encoder_mutex;
  m2_params.encoder_time = 0; // Init time
 

  // Create feedback tasks, each receives its MotorTaskParams pointer
  xTaskCreatePinnedToCore(motorFeedbackTask, "Motor1Feedback", 4096, (void*)&m1_params, 1, NULL, 1);
  xTaskCreatePinnedToCore(motorFeedbackTask, "Motor2Feedback", 4096, (void*)&m2_params, 1, NULL, 1);

  // Sync time
  rmw_uros_sync_session(1000);
}

void loop() {
  current = millis();
  if(current - prev_publish >= 20){
    prev_publish = current;
    publish_time = true;
  }
  if(current - prev_command >= 50)
  {
    prev_command = current;
    command_time = true;
  }
  if(publish_time){
    publish_time = false;
    // If feedback tasks signalled new encoder data, publish it from the main thread
    if (encoder_updated) {
      if (encoder_mutex != NULL) {
        if (xSemaphoreTake(encoder_mutex, (TickType_t)5) == pdTRUE) {
          // Map 6-float array to JointState
          // encoder_data layout presumed: [M1_POS, M1_SPD, ?, M2_POS, M2_SPD, ?]
          encoder_msg.position.data[0] = (double)encoder_data[0];
          encoder_msg.velocity.data[0] = (double)encoder_data[1];
          encoder_msg.position.data[1] = (double)encoder_data[3];
          encoder_msg.velocity.data[1] = (double)encoder_data[4];
          
          // Use the latest time from the params (nanoseconds)
          int64_t latest_time = (m1_params.encoder_time > m2_params.encoder_time) ? m1_params.encoder_time : m2_params.encoder_time;
          encoder_msg.header.stamp.sec = (int32_t)(latest_time / 1000000000);
          encoder_msg.header.stamp.nanosec = (uint32_t)(latest_time % 1000000000);
          
          RCSOFTCHECK(rcl_publish(&encoder_pub, &encoder_msg, NULL));
          xSemaphoreGive(encoder_mutex);
        }
      } else {
          encoder_msg.position.data[0] = (double)encoder_data[0];
          encoder_msg.velocity.data[0] = (double)encoder_data[1];
          encoder_msg.position.data[1] = (double)encoder_data[3];
          encoder_msg.velocity.data[1] = (double)encoder_data[4];
          
           int64_t latest_time = (m1_params.encoder_time > m2_params.encoder_time) ? m1_params.encoder_time : m2_params.encoder_time;
          encoder_msg.header.stamp.sec = (int32_t)(latest_time / 1000000000);
          encoder_msg.header.stamp.nanosec = (uint32_t)(latest_time % 1000000000);
          
          RCSOFTCHECK(rcl_publish(&encoder_pub, &encoder_msg, NULL));
      }
      encoder_updated = false;
    }
  }
  
  if(command_time)
  {
    command_time = false;
    current_wheel_velocity[0] = (1-ramp_rate)*current_wheel_velocity[0] + ramp_rate*wheel_velocity[0];
    current_wheel_velocity[1] = (1-ramp_rate)*current_wheel_velocity[1] + ramp_rate*wheel_velocity[1];
    if(!shutDown){
      sendCommand(UART1_PORT,COMM_SET_RPM,(int32_t)(current_wheel_velocity[0]*RAD_TO_ERPM));
      sendCommand(UART2_PORT,COMM_SET_RPM,-1*(int32_t)(current_wheel_velocity[1]*RAD_TO_ERPM));
    }
    sendCommand(UART1_PORT,COMM_GET_VALUES,0);
    sendCommand(UART2_PORT,COMM_GET_VALUES,0);
  }
  
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
}

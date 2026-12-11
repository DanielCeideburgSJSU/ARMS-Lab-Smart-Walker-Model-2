#include <Arduino.h>
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/float64.h>
#include <std_msgs/msg/bool.h>
#include <sensor_msgs/msg/joint_state.h>
#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>

#include "MotorSerialDefinitions.h"
#include "UARTMotorFunctions.h"

// Motor 1 (V2.0 protocol) pins
#define M1_TX_PIN    2
#define M1_RX_PIN    4
#define M1_PROTOCOL  MOTOR_PROTOCOL_V2

// Motor 2 (V3.0 protocol) pins
#define M2_TX_PIN    17
#define M2_RX_PIN    16
#define M2_PROTOCOL  MOTOR_PROTOCOL_V3

#define RCCHECK(fn)      { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn)  { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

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

MotorEncoder encoder_data[2];

volatile bool encoder_updated = false;
SemaphoreHandle_t encoder_mutex = NULL;

static MotorTaskParams m1_params;
static MotorTaskParams m2_params;

float wheel_velocity[2] = {0.0f, 0.0f};
float current_wheel_velocity[2] = {0.0f, 0.0f};
float ramp_rate = 0.1f;
bool shutDown = true;
uint32_t current = 0;
uint32_t prev_publish = 0;
uint32_t prev_command = 0;
bool publish_time = false;
bool command_time = false;

void error_loop() {
    while(1) { delay(100); }
}

void leftWheelVelocityCallback(const void * msgin) {
    const std_msgs__msg__Float64 * msg = (const std_msgs__msg__Float64 *)msgin;
    if      (msg->data >  10) wheel_velocity[0] =  10;
    else if (msg->data < -10) wheel_velocity[0] = -10;
    else                      wheel_velocity[0] = msg->data;
}

void rightWheelVelocityCallback(const void * msgin) {
    const std_msgs__msg__Float64 * msg = (const std_msgs__msg__Float64 *)msgin;
    if      (msg->data >  10) wheel_velocity[1] =  10;
    else if (msg->data < -10) wheel_velocity[1] = -10;
    else                      wheel_velocity[1] = msg->data;
}

void shutdownCallback(const void * msgin) {
    const std_msgs__msg__Bool * msg = (const std_msgs__msg__Bool *)msgin;
    shutDown = msg->data;
}

void setupUART(uart_port_t uart_num, int tx_pin, int rx_pin) {
    uart_config_t uart_config = {
        .baud_rate  = 921600,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB
    };

    uart_driver_install(uart_num, BUF_SIZE, BUF_SIZE, 0, NULL, 0);
    uart_param_config(uart_num, &uart_config);
    uart_set_pin(uart_num, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

void setup() {
    Serial.begin(115200);
    set_microros_serial_transports(Serial);
    delay(2000);

    allocator = rcl_get_default_allocator();

    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
    RCCHECK(rclc_node_init_default(&node, "micro_ros_arduino_node", "", &support));

    RCCHECK(rclc_publisher_init_default(
        &encoder_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
        "encoder_data"));

    RCCHECK(rclc_publisher_init_default(
        &debug_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
        "debug_info"));

    RCCHECK(rclc_subscription_init_default(
        &left_wheel_velocity_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64),
        "left_wheel_velocity"));

    RCCHECK(rclc_subscription_init_default(
        &right_wheel_velocity_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64),
        "right_wheel_velocity"));

    RCCHECK(rclc_subscription_init_default(
        &shutdown_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "shutdown"));

    RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
    RCCHECK(rclc_executor_add_subscription(&executor, &left_wheel_velocity_sub,  &left_wheel_velocity_msg,  &leftWheelVelocityCallback,  ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(&executor, &right_wheel_velocity_sub, &right_wheel_velocity_msg, &rightWheelVelocityCallback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(&executor, &shutdown_sub,             &shutdown_msg,             &shutdownCallback,           ON_NEW_DATA));

    sensor_msgs__msg__JointState__init(&encoder_msg);
    rosidl_runtime_c__String__Sequence__init(&encoder_msg.name, 2);
    rosidl_runtime_c__String__assign(&encoder_msg.name.data[0], "left_wheel");
    rosidl_runtime_c__String__assign(&encoder_msg.name.data[1], "right_wheel");
    rosidl_runtime_c__double__Sequence__init(&encoder_msg.position, 2);
    rosidl_runtime_c__double__Sequence__init(&encoder_msg.velocity, 2);
    rosidl_runtime_c__double__Sequence__init(&encoder_msg.effort, 0);

    std_msgs__msg__Float32MultiArray__init(&debug_msg);
    rosidl_runtime_c__float__Sequence__init(&debug_msg.data, 6);

    setupUART(UART_NUM_1, M1_TX_PIN, M1_RX_PIN);
    setupUART(UART_NUM_2, M2_TX_PIN, M2_RX_PIN);

    encoder_mutex = xSemaphoreCreateMutex();

    m1_params.uart_num      = UART_NUM_1;
    m1_params.encoder_data  = encoder_data;
    m1_params.updated_flag  = &encoder_updated;
    m1_params.mutex         = encoder_mutex;
    m1_params.encoder_time  = 0;
    m1_params.protocol      = M1_PROTOCOL;

    m2_params.uart_num      = UART_NUM_2;
    m2_params.encoder_data  = encoder_data;
    m2_params.updated_flag  = &encoder_updated;
    m2_params.mutex         = encoder_mutex;
    m2_params.encoder_time  = 0;
    m2_params.protocol      = M2_PROTOCOL;

    xTaskCreatePinnedToCore(motorFeedbackTask, "Motor1Feedback", 4096, (void*)&m1_params, 1, NULL, 1);
    xTaskCreatePinnedToCore(motorFeedbackTask, "Motor2Feedback", 4096, (void*)&m2_params, 1, NULL, 1);

    rmw_uros_sync_session(1000);
}

void loop() {
    current = millis();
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
        if (encoder_updated) {
            if (encoder_mutex != NULL) {
                if (xSemaphoreTake(encoder_mutex, (TickType_t)5) == pdTRUE) {
                    encoder_msg.position.data[0] = (double)encoder_data[0].position;
                    encoder_msg.velocity.data[0] = (double)encoder_data[0].velocity;
                    encoder_msg.position.data[1] = (double)encoder_data[1].position;
                    encoder_msg.velocity.data[1] = (double)encoder_data[1].velocity;

                    int64_t epoch_ns  = rmw_uros_epoch_nanos();
                    int64_t boot_ns   = esp_timer_get_time() * 1000LL;
                    int64_t latest_boot = (m1_params.encoder_time > m2_params.encoder_time)
                                         ? m1_params.encoder_time : m2_params.encoder_time;
                    int64_t latest_time = epoch_ns - (boot_ns - latest_boot);
                    encoder_msg.header.stamp.sec    = (int32_t)(latest_time / 1000000000LL);
                    encoder_msg.header.stamp.nanosec = (uint32_t)(latest_time % 1000000000LL);

                    RCSOFTCHECK(rcl_publish(&encoder_pub, &encoder_msg, NULL));
                    xSemaphoreGive(encoder_mutex);
                }
            } else {
                encoder_msg.position.data[0] = (double)encoder_data[0].position;
                encoder_msg.velocity.data[0] = (double)encoder_data[0].velocity;
                encoder_msg.position.data[1] = (double)encoder_data[1].position;
                encoder_msg.velocity.data[1] = (double)encoder_data[1].velocity;

                int64_t epoch_ns  = rmw_uros_epoch_nanos();
                int64_t boot_ns   = esp_timer_get_time() * 1000LL;
                int64_t latest_boot = (m1_params.encoder_time > m2_params.encoder_time)
                                     ? m1_params.encoder_time : m2_params.encoder_time;
                int64_t latest_time = epoch_ns - (boot_ns - latest_boot);
                encoder_msg.header.stamp.sec    = (int32_t)(latest_time / 1000000000LL);
                encoder_msg.header.stamp.nanosec = (uint32_t)(latest_time % 1000000000LL);

                RCSOFTCHECK(rcl_publish(&encoder_pub, &encoder_msg, NULL));
            }
            encoder_updated = false;
        }
    }

    if (command_time) {
        command_time = false;
        current_wheel_velocity[0] = (1 - ramp_rate) * current_wheel_velocity[0] + ramp_rate * wheel_velocity[0];
        current_wheel_velocity[1] = (1 - ramp_rate) * current_wheel_velocity[1] + ramp_rate * wheel_velocity[1];
        if (!shutDown) {
            sendCommand(UART_NUM_1, M1_PROTOCOL, MOTOR_CMD_SET_RPM,  (int32_t)(current_wheel_velocity[0] * RAD_TO_ERPM));
            sendCommand(UART_NUM_2, M2_PROTOCOL, MOTOR_CMD_SET_RPM, (int32_t)(current_wheel_velocity[1] * RAD_TO_ERPM));
        }
        sendCommand(UART_NUM_1, M1_PROTOCOL, MOTOR_CMD_GET_VALUES, 0);
        sendCommand(UART_NUM_2, M2_PROTOCOL, MOTOR_CMD_GET_VALUES, 0);
    }

    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
}

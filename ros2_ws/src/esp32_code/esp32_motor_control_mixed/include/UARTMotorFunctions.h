#ifndef UARTMotorFunctions_h
#define UARTMotorFunctions_h

#include <Arduino.h>
#include "driver/uart.h"
#include <micro_ros_platformio.h>
#include "MotorSerialDefinitions.h"

#define BUF_SIZE 256

typedef struct {
    float position;
    float velocity;
} MotorEncoder;

typedef struct {
    uart_port_t uart_num;
    MotorEncoder *encoder_data;
    volatile bool *updated_flag;
    SemaphoreHandle_t mutex;
    int64_t encoder_time;
    MotorProtocol protocol;
} MotorTaskParams;

// Dispatch to the correct protocol implementation based on 'protocol'.
void sendCommand(uart_port_t uart_num, MotorProtocol protocol, MotorCommand command, int32_t value);
void motorFeedbackTask(void* pvParameters);
void print_received_buf(const uint8_t* buf, int len);

#endif

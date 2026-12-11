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
  int32_t tach;     // raw tachometer count from COMM_GET_VALUES (diagnostics)
  float motor_current;   // A (diagnostics)
  float input_current;   // A (diagnostics)
  uint8_t fault;         // driver fault code, 0 = none
} MotorEncoder;

// Parameters passed to each feedback FreeRTOS task.
typedef struct {
    uart_port_t uart_num;
    MotorEncoder *encoder_data;      // shared array of 2 (one per motor)
    volatile bool *updated_flag;
    SemaphoreHandle_t mutex;
    int64_t encoder_time;
} MotorTaskParams;

uint16_t crc16(const uint8_t *buf, uint16_t len);
void sendCommand(uart_port_t uart_num, COMM_PACKET_ID command, int32_t value);
// Returns the new remainder length.
int parseFeedback(uint8_t* buf, uint8_t* remainder, int buf_len, int rem_len, MotorTaskParams* params);
void process_command(const uint8_t* command, uint8_t len, MotorTaskParams* params);
void motorFeedbackTask(void* pvParameters);
void print_received_serial(uint8_t* buf, uart_port_t uart_num);
void print_received_buf(const uint8_t* buf, int len);

#endif

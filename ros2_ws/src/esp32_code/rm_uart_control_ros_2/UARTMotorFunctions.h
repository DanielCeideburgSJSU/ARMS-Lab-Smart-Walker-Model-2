#ifndef UARTMotorFunctions_h
#define UARTMotorFunctions_h
#include <Arduino.h>
#include "driver/uart.h"
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <std_msgs/msg/float32_multi_array.h>
#include "MotorSerialDefinitions.h"

// Parameters passed to each feedback FreeRTOS task. Use this instead of globals.
typedef struct {
	uart_port_t uart_num;           // which UART this task reads from
	float *encoder_data;           // pointer to shared encoder array (length 6)
	volatile bool *updated_flag;   // pointer to volatile flag set when new data arrives
	SemaphoreHandle_t mutex;       // mutex protecting encoder_data
  	int64_t encoder_time;
 
} MotorTaskParams;
uint16_t crc16(const uint8_t *buf, uint16_t len);
void sendSpeedCommand(uart_port_t uart_num, int32_t erpm);
void sendCommand(uart_port_t uart_num, COMM_PACKET_ID command, int32_t value);
// parseFeedback will return the new remainder length. It receives a pointer to
// MotorTaskParams so processed frames know where to store data and how to signal
// the main loop.
int parseFeedback(uint8_t* buf, uint8_t* remainder, uint8_t* command, int buf_len, int rem_len, MotorTaskParams* params);
// process_command now accepts the task params pointer instead of using extern globals
void process_command(uint8_t* command, uint8_t len, MotorTaskParams* params);
void motorFeedbackTask(void* pvParameters);
void print_received_serial(uint8_t* buf, uart_port_t uart_num);
void print_received_buf(uint8_t* buf, int len);
 #endif

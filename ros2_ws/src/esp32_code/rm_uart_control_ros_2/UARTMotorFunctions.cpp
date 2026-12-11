#include "UARTMotorFunctions.h"
#include "driver/uart.h"
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <std_msgs/msg/float32_multi_array.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#define UART1_PORT UART_NUM_1
#define UART2_PORT UART_NUM_2
#define BUF_SIZE (256)

extern float encoder_data[];


// CRC16 helper (CubeMars protocol)
uint16_t crc16(const uint8_t *buf, uint16_t len) {
  const unsigned short crc16_tab[] = { 0x0000, 0x1021, 0x2042, 0x3063, 0x4084,
0x50a5, 0x60c6, 0x70e7, 0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad,
0xe1ce, 0xf1ef, 0x1231, 0x0210, 0x3273, 0x2252, 0x52b5, 0x4294, 0x72f7,
0x62d6, 0x9339, 0x8318, 0xb37b, 0xa35a, 0xd3bd, 0xc39c, 0xf3ff, 0xe3de,
0x2462, 0x3443, 0x0420, 0x1401, 0x64e6, 0x74c7, 0x44a4, 0x5485, 0xa56a,
0xb54b, 0x8528, 0x9509, 0xe5ee, 0xf5cf, 0xc5ac, 0xd58d, 0x3653, 0x2672,
0x1611, 0x0630, 0x76d7, 0x66f6, 0x5695, 0x46b4, 0xb75b, 0xa77a, 0x9719,
0x8738, 0xf7df, 0xe7fe, 0xd79d, 0xc7bc, 0x48c4, 0x58e5, 0x6886, 0x78a7,
0x0840, 0x1861, 0x2802, 0x3823, 0xc9cc, 0xd9ed, 0xe98e, 0xf9af, 0x8948,
0x9969, 0xa90a, 0xb92b, 0x5af5, 0x4ad4, 0x7ab7, 0x6a96, 0x1a71, 0x0a50,
0x3a33, 0x2a12, 0xdbfd, 0xcbdc, 0xfbbf, 0xeb9e, 0x9b79, 0x8b58, 0xbb3b,
0xab1a, 0x6ca6, 0x7c87, 0x4ce4, 0x5cc5, 0x2c22, 0x3c03, 0x0c60, 0x1c41,
0xedae, 0xfd8f, 0xcdec, 0xddcd, 0xad2a, 0xbd0b, 0x8d68, 0x9d49, 0x7e97,
0x6eb6, 0x5ed5, 0x4ef4, 0x3e13, 0x2e32, 0x1e51, 0x0e70, 0xff9f, 0xefbe,
0xdfdd, 0xcffc, 0xbf1b, 0xaf3a, 0x9f59, 0x8f78, 0x9188, 0x81a9, 0xb1ca,
0xa1eb, 0xd10c, 0xc12d, 0xf14e, 0xe16f, 0x1080, 0x00a1, 0x30c2, 0x20e3,
0x5004, 0x4025, 0x7046, 0x6067, 0x83b9, 0x9398, 0xa3fb, 0xb3da, 0xc33d,
0xd31c, 0xe37f, 0xf35e, 0x02b1, 0x1290, 0x22f3, 0x32d2, 0x4235, 0x5214,
0x6277, 0x7256, 0xb5ea, 0xa5cb, 0x95a8, 0x8589, 0xf56e, 0xe54f, 0xd52c,
0xc50d, 0x34e2, 0x24c3, 0x14a0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
0xa7db, 0xb7fa, 0x8799, 0x97b8, 0xe75f, 0xf77e, 0xc71d, 0xd73c, 0x26d3,
0x36f2, 0x0691, 0x16b0, 0x6657, 0x7676, 0x4615, 0x5634, 0xd94c, 0xc96d,
0xf90e, 0xe92f, 0x99c8, 0x89e9, 0xb98a, 0xa9ab, 0x5844, 0x4865, 0x7806, 
0x6827, 0x18c0, 0x08e1, 0x3882, 0x28a3, 0xcb7d, 0xdb5c, 0xeb3f, 0xfb1e,
0x8bf9, 0x9bd8, 0xabbb, 0xbb9a, 0x4a75, 0x5a54, 0x6a37, 0x7a16, 0x0af1,
0x1ad0, 0x2ab3, 0x3a92, 0xfd2e, 0xed0f, 0xdd6c, 0xcd4d, 0xbdaa, 0xad8b,
0x9de8, 0x8dc9, 0x7c26, 0x6c07, 0x5c64, 0x4c45, 0x3ca2, 0x2c83, 0x1ce0,
0x0cc1, 0xef1f, 0xff3e, 0xcf5d, 0xdf7c, 0xaf9b, 0xbfba, 0x8fd9, 0x9ff8,
0x6e17, 0x7e36, 0x4e55, 0x5e74, 0x2e93, 0x3eb2, 0x0ed1, 0x1ef0 };
  uint16_t cksum = 0;
  for (uint16_t i = 0; i < len; i++) {
    cksum = crc16_tab[((cksum >> 12) ^ (buf[i] >> 4)) & 0x0F] ^ (cksum << 4);
    cksum = crc16_tab[((cksum >> 12) ^ (buf[i] & 0x0F)) & 0x0F] ^ (cksum << 4);
  }
  return cksum;
}

void sendCommand(uart_port_t uart_num, COMM_PACKET_ID command, int32_t value)
{
  uint8_t payload[13];
  uint8_t payload_length = 0;
  if(command == COMM_GET_VALUES)
  {
    payload[0] = COMM_GET_VALUES;
    payload_length = 1;
  }
  else if(command == COMM_SET_RPM)
  {
    payload[0] = 0x08; // COMM_SET_RPM
    payload[1] = (value >> 24) & 0xFF;
    payload[2] = (value >> 16) & 0xFF;
    payload[3] = (value >> 8) & 0xFF;
    payload[4] = value & 0xFF;
    payload_length = 5;
  }
  else
  {
    return;
  }
  if(payload_length == 0)
  {
    return;
  }
  // build packet in fixed-size buffer to avoid VLAs
  uint8_t packet[64];
  int packet_len = 0;
  packet[0] = 0x02; // Frame head
  packet[1] = payload_length;
  memcpy(&packet[2], payload, payload_length);
  uint16_t crc = crc16(payload, payload_length);
  packet[2 + payload_length] = (crc >> 8) & 0xFF;
  packet[3 + payload_length] = crc & 0xFF;
  packet[4 + payload_length] = 0x03; // Frame tail
  packet_len = payload_length + 5;
  
  //print_received_buf(packet, packet_len);

  uart_write_bytes(uart_num, (const char*)packet, packet_len);
}
// Send speed command to motor
void sendSpeedCommand(uart_port_t uart_num, int32_t erpm) {
  uint8_t payload[5];
  payload[0] = 0x08; // COMM_SET_RPM
  payload[1] = (erpm >> 24) & 0xFF;
  payload[2] = (erpm >> 16) & 0xFF;
  payload[3] = (erpm >> 8) & 0xFF;
  payload[4] = erpm & 0xFF;
  uint8_t packet[64];
  int packet_len = 0;
  packet[0] = 0x02; // Frame head
  packet[1] = sizeof(payload);
  memcpy(&packet[2], payload, sizeof(payload));
  uint16_t crc = crc16(payload, sizeof(payload));
  packet[2 + sizeof(payload)] = (crc >> 8) & 0xFF;
  packet[3 + sizeof(payload)] = crc & 0xFF;
  packet[4 + sizeof(payload)] = 0x03; // Frame tail
  packet_len = 5 + sizeof(payload);

  print_received_buf(packet, packet_len);

  uart_write_bytes(uart_num, (const char*)packet, packet_len);
}
// Parse feedback packet into telemetry
// ...existing code...
int parseFeedback(uint8_t* buf, uint8_t* remainder, uint8_t* command, int buf_len, int rem_len, MotorTaskParams* params) {
  // Assemble continuous stream from previous remainder + new buf
  int total = rem_len + buf_len;
  if (total <= 0) return 0;

  uint8_t* parser = (uint8_t*) malloc(total);
  if (!parser) {
    // allocation failed, nothing to parsefloat
    return rem_len; // keep previous remainder
  }
  if (rem_len > 0) {
    memcpy(parser, remainder, rem_len);
  }
  memcpy(parser + rem_len, buf, buf_len);

  int command_length = 0;
  int i = 0;

  // Parse using a robust state: look for head, read length, validate CRC and tail,
  // and only then accept the packet. If validation fails, advance one byte and retry.
  while (i < total) {
    // find next potential frame head
    if (parser[i] != 0x02) {
      i++;
      continue;
    }

    // need at least 2 bytes to read payload length
    if (i + 1 >= total) {
      // incomplete header -> keep remainder starting at i
      break;
    }

    uint8_t payload_length = parser[i + 1];

    // sanity check payload_length to avoid absurd allocations/reads
    if (payload_length > (BUF_SIZE - 5)) {
      // invalid length, skip this head and continue searching
      i++;
      continue;
    }

    int pkt_len = payload_length + 5; // head(1)+len(1)+payload(N)+crc(2)+tail(1)

    // if full packet not yet in buffer, keep remainder starting at this head
    if (i + pkt_len > total) {
      break;
    }

    // check tail at expected position
    if (parser[i + pkt_len - 1] != 0x03) {
      // tail mismatch -> this head was likely in payload, skip it
      i++;
      continue;
    }

    // verify CRC over payload
    uint16_t crc_received = ((uint16_t)parser[i + 2 + payload_length] << 8) | parser[i + 3 + payload_length];
    uint16_t crc_calc = crc16(&parser[i + 2], payload_length);
    if (crc_received != crc_calc) {
      // CRC failed -> skip this head and continue
      i++;
      continue;
    }

    // packet valid -> copy/handle it
    if (command_length + pkt_len <= BUF_SIZE) {
      memcpy(&command[command_length], &parser[i], pkt_len);
      process_command(&command[command_length], pkt_len, params);
      command_length += pkt_len;
    }
    // advance past this packet
    i += pkt_len;
  }

  // compute new remainder: bytes from i .. total-1
  int new_rem = 0;
  if (i < total) {
    new_rem = total - i;
    if (new_rem > BUF_SIZE) new_rem = BUF_SIZE;
    memmove(remainder, &parser[i], new_rem);
  } else {
    new_rem = 0;
  }

  free(parser);
  return new_rem;
}

void process_command(uint8_t* command,uint8_t len, MotorTaskParams* params)
{
  if(len < 6)
  {
    return;
  }
  if(command[0] != 0x02 || command[len-1] != 0x03)
  {
    return;
  }

  uint8_t payload_length = command[1];
  uint8_t command_type = command[2];
  // check for specific telemetry packet (example: 0x32) and expected length
  if (command_type == 0x32 && len >= 14)
  {
    int32_t motor_pos = ((int32_t)command[3] << 24) | ((int32_t)command[4] << 16) | ((int32_t)command[5] << 8) | ((int32_t)command[6]);
    int32_t motor_speed = ((int32_t)command[7] << 24) | ((int32_t)command[8] << 16) | ((int32_t)command[9] << 8) | ((int32_t)command[10]);

    // map UART to motor index: M1 -> indices 0..2 , M2 -> indices 3..5 (matching encoder_data[6] in .ino)
    int motor_idx = (params->uart_num == UART1_PORT) ? 0 : 1;
    float sign = -1 * (float) motor_idx;
    // Protect multi-byte writes to shared encoder_data with the provided mutex
    if (params->mutex != NULL) {
      if (xSemaphoreTake(params->mutex, (TickType_t)5) == pdTRUE) {
        params->encoder_data[motor_idx * 3 + 0] = (float)motor_pos;
        params->encoder_data[motor_idx * 3 + 1] = sign * (float)motor_speed;
        xSemaphoreGive(params->mutex);
      }
    } else {
      // no mutex provided — write directly (less safe)
      params->encoder_data[motor_idx * 3 + 0] = (float)motor_pos;
      params->encoder_data[motor_idx * 3 + 1] = sign * (float)motor_speed;
    }

    // signal main loop to publish
    if (params->updated_flag) {
      *(params->updated_flag) = true;
    }

    // debug print
    Serial.print("M");
    Serial.print((params->uart_num == UART1_PORT) ? "1" : "2");
    Serial.print(" pos=");
    Serial.print(motor_pos);
    Serial.print(" spd=");
    Serial.println(motor_speed);
  }
  else if (command_type == COMM_GET_VALUES && len == 78)
  {
    int32_t motor_pos = ((uint32_t)command[56] << 24) | ((uint32_t)command[57] << 16) | ((uint32_t)command[58] << 8) | ((uint32_t)command[59]);
    int32_t motor_speed = ((uint32_t)command[25] << 24) | ((uint32_t)command[26] << 16) | ((uint32_t)command[27] << 8) | ((uint32_t)command[28]);
    // map UART to motor index: M1 -> indices 0..2 , M2 -> indices 3..5 (matching encoder_data[6] in .ino)
    int motor_idx = (params->uart_num == UART1_PORT) ? 0 : 1;
    float sign = (motor_idx == 0) ? 1.0 : -1.0;
    // Protect multi-byte writes to shared encoder_data with the provided mutex
    if (params->mutex != NULL) {
      if (xSemaphoreTake(params->mutex, (TickType_t)5) == pdTRUE) {
        params->encoder_data[motor_idx * 3 + 0] = (float)(motor_pos/1000000*3.14/180);
        params->encoder_data[motor_idx * 3 + 1] = sign * (float)motor_speed/RAD_TO_ERPM;
        params->encoder_time = rmw_uros_epoch_nanos();
        xSemaphoreGive(params->mutex);
      }
    } else {
      // no mutex provided — write directly (less safe)
      params->encoder_data[motor_idx * 3 + 0] = (float)motor_pos/10000*3.14/180;
      params->encoder_data[motor_idx * 3 + 1] = sign * (float)motor_speed/RAD_TO_ERPM;
      params->encoder_time = rmw_uros_epoch_nanos();
    }

    // signal main loop to publish
    if (params->updated_flag) {
      *(params->updated_flag) = true;
    }

    // debug print
    Serial.print("M");
    Serial.print((params->uart_num == UART1_PORT) ? "1" : "2");
    Serial.print(" pos=");
    Serial.print(motor_pos);
    Serial.print(" spd=");
    Serial.println(motor_speed);
  }
  else
  {
    print_received_buf(command,len);
  }
}
// Feedback task for a given UART
void motorFeedbackTask(void* pvParameters) {
  MotorTaskParams* params = (MotorTaskParams*)pvParameters;
  uart_port_t uart_num = params->uart_num;
  const char* label = (uart_num == UART1_PORT) ? "M1" : "M2";
  uint8_t buf[BUF_SIZE];
  uint8_t remainder[BUF_SIZE];
  uint8_t command[BUF_SIZE];
  int rem_length = 0;

  while (true) {
    int len = uart_read_bytes(uart_num, buf, BUF_SIZE, 50 / portTICK_PERIOD_MS);
    if (len > 0) {
        //Serial.println(label);
        //print_received_buf(buf,len);
        rem_length = parseFeedback(buf, remainder, command, len, rem_length, params);
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}


void print_received_serial(uint8_t* buf, uart_port_t uart_num){
  int len;
  len = uart_read_bytes(uart_num, buf, BUF_SIZE, 50 / portTICK_PERIOD_MS);
  if(len > 0) {
    for(int i = 0; i < len; i++)
    {
      Serial.print(buf[i],HEX);
      Serial.print(" ");
    }
    Serial.println();
  }
}

void print_received_buf(uint8_t* buf, int len)
{
  if(len > 0) {
    for(int i = 0; i < len; i++)
    {
      Serial.print(buf[i],HEX);
      Serial.print(" ");
    }
    Serial.println();
  }
}

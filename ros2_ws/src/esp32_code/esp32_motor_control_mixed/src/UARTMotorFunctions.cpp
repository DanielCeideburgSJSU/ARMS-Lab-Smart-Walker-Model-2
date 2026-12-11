#include "UARTMotorFunctions.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

// ─── CRC ───────────────────────────────────────────────────────────────────────

// V2: nibble-based CRC-16/CCITT (4 bits per step, indexes only first 16 table entries)
static uint16_t crc16_v2(const uint8_t *buf, uint16_t len) {
    static const uint16_t tab[256] = {
        0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7,
        0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef,
        0x1231, 0x0210, 0x3273, 0x2252, 0x52b5, 0x4294, 0x72f7, 0x62d6,
        0x9339, 0x8318, 0xb37b, 0xa35a, 0xd3bd, 0xc39c, 0xf3ff, 0xe3de,
        0x2462, 0x3443, 0x0420, 0x1401, 0x64e6, 0x74c7, 0x44a4, 0x5485,
        0xa56a, 0xb54b, 0x8528, 0x9509, 0xe5ee, 0xf5cf, 0xc5ac, 0xd58d,
        0x3653, 0x2672, 0x1611, 0x0630, 0x76d7, 0x66f6, 0x5695, 0x46b4,
        0xb75b, 0xa77a, 0x9719, 0x8738, 0xf7df, 0xe7fe, 0xd79d, 0xc7bc,
        0x48c4, 0x58e5, 0x6886, 0x78a7, 0x0840, 0x1861, 0x2802, 0x3823,
        0xc9cc, 0xd9ed, 0xe98e, 0xf9af, 0x8948, 0x9969, 0xa90a, 0xb92b,
        0x5af5, 0x4ad4, 0x7ab7, 0x6a96, 0x1a71, 0x0a50, 0x3a33, 0x2a12,
        0xdbfd, 0xcbdc, 0xfbbf, 0xeb9e, 0x9b79, 0x8b58, 0xbb3b, 0xab1a,
        0x6ca6, 0x7c87, 0x4ce4, 0x5cc5, 0x2c22, 0x3c03, 0x0c60, 0x1c41,
        0xedae, 0xfd8f, 0xcdec, 0xddcd, 0xad2a, 0xbd0b, 0x8d68, 0x9d49,
        0x7e97, 0x6eb6, 0x5ed5, 0x4ef4, 0x3e13, 0x2e32, 0x1e51, 0x0e70,
        0xff9f, 0xefbe, 0xdfdd, 0xcffc, 0xbf1b, 0xaf3a, 0x9f59, 0x8f78,
        0x9188, 0x81a9, 0xb1ca, 0xa1eb, 0xd10c, 0xc12d, 0xf14e, 0xe16f,
        0x1080, 0x00a1, 0x30c2, 0x20e3, 0x5004, 0x4025, 0x7046, 0x6067,
        0x83b9, 0x9398, 0xa3fb, 0xb3da, 0xc33d, 0xd31c, 0xe37f, 0xf35e,
        0x02b1, 0x1290, 0x22f3, 0x32d2, 0x4235, 0x5214, 0x6277, 0x7256,
        0xb5ea, 0xa5cb, 0x95a8, 0x8589, 0xf56e, 0xe54f, 0xd52c, 0xc50d,
        0x34e2, 0x24c3, 0x14a0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
        0xa7db, 0xb7fa, 0x8799, 0x97b8, 0xe75f, 0xf77e, 0xc71d, 0xd73c,
        0x26d3, 0x36f2, 0x0691, 0x16b0, 0x6657, 0x7676, 0x4615, 0x5634,
        0xd94c, 0xc96d, 0xf90e, 0xe92f, 0x99c8, 0x89e9, 0xb98a, 0xa9ab,
        0x5844, 0x4865, 0x7806, 0x6827, 0x18c0, 0x08e1, 0x3882, 0x28a3,
        0xcb7d, 0xdb5c, 0xeb3f, 0xfb1e, 0x8bf9, 0x9bd8, 0xabbb, 0xbb9a,
        0x4a75, 0x5a54, 0x6a37, 0x7a16, 0x0af1, 0x1ad0, 0x2ab3, 0x3a92,
        0xfd2e, 0xed0f, 0xdd6c, 0xcd4d, 0xbdaa, 0xad8b, 0x9de8, 0x8dc9,
        0x7c26, 0x6c07, 0x5c64, 0x4c45, 0x3ca2, 0x2c83, 0x1ce0, 0x0cc1,
        0xef1f, 0xff3e, 0xcf5d, 0xdf7c, 0xaf9b, 0xbfba, 0x8fd9, 0x9ff8,
        0x6e17, 0x7e36, 0x4e55, 0x5e74, 0x2e93, 0x3eb2, 0x0ed1, 0x1ef0,
    };
    uint16_t cksum = 0;
    for (uint16_t i = 0; i < len; i++) {
        cksum = tab[((cksum >> 12) ^ (buf[i] >> 4)) & 0x0F] ^ (cksum << 4);
        cksum = tab[((cksum >> 12) ^ (buf[i] & 0x0F)) & 0x0F] ^ (cksum << 4);
    }
    return cksum;
}

// V3: byte-level CRC-16/CCITT (per AK-series manual v3.2.0)
static uint16_t crc16_v3(const uint8_t *buf, uint16_t len) {
    static const uint16_t tab[256] = {
        0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7,
        0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef,
        0x1231, 0x0210, 0x3273, 0x2252, 0x52b5, 0x4294, 0x72f7, 0x62d6,
        0x9339, 0x8318, 0xb37b, 0xa35a, 0xd3bd, 0xc39c, 0xf3ff, 0xe3de,
        0x2462, 0x3443, 0x0420, 0x1401, 0x64e6, 0x74c7, 0x44a4, 0x5485,
        0xa56a, 0xb54b, 0x8528, 0x9509, 0xe5ee, 0xf5cf, 0xc5ac, 0xd58d,
        0x3653, 0x2672, 0x1611, 0x0630, 0x76d7, 0x66f6, 0x5695, 0x46b4,
        0xb75b, 0xa77a, 0x9719, 0x8738, 0xf7df, 0xe7fe, 0xd79d, 0xc7bc,
        0x48c4, 0x58e5, 0x6886, 0x78a7, 0x0840, 0x1861, 0x2802, 0x3823,
        0xc9cc, 0xd9ed, 0xe98e, 0xf9af, 0x8948, 0x9969, 0xa90a, 0xb92b,
        0x5af5, 0x4ad4, 0x7ab7, 0x6a96, 0x1a71, 0x0a50, 0x3a33, 0x2a12,
        0xdbfd, 0xcbdc, 0xfbbf, 0xeb9e, 0x9b79, 0x8b58, 0xbb3b, 0xab1a,
        0x6ca6, 0x7c87, 0x4ce4, 0x5cc5, 0x2c22, 0x3c03, 0x0c60, 0x1c41,
        0xedae, 0xfd8f, 0xcdec, 0xddcd, 0xad2a, 0xbd0b, 0x8d68, 0x9d49,
        0x7e97, 0x6eb6, 0x5ed5, 0x4ef4, 0x3e13, 0x2e32, 0x1e51, 0x0e70,
        0xff9f, 0xefbe, 0xdfdd, 0xcffc, 0xbf1b, 0xaf3a, 0x9f59, 0x8f78,
        0x9188, 0x81a9, 0xb1ca, 0xa1eb, 0xd10c, 0xc12d, 0xf14e, 0xe16f,
        0x1080, 0x00a1, 0x30c2, 0x20e3, 0x5004, 0x4025, 0x7046, 0x6067,
        0x83b9, 0x9398, 0xa3fb, 0xb3da, 0xc33d, 0xd31c, 0xe37f, 0xf35e,
        0x02b1, 0x1290, 0x22f3, 0x32d2, 0x4235, 0x5214, 0x6277, 0x7256,
        0xb5ea, 0xa5cb, 0x95a8, 0x8589, 0xf56e, 0xe54f, 0xd52c, 0xc50d,
        0x34e2, 0x24c3, 0x14a0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
        0xa7db, 0xb7fa, 0x8799, 0x97b8, 0xe75f, 0xf77e, 0xc71d, 0xd73c,
        0x26d3, 0x36f2, 0x0691, 0x16b0, 0x6657, 0x7676, 0x4615, 0x5634,
        0xd94c, 0xc96d, 0xf90e, 0xe92f, 0x99c8, 0x89e9, 0xb98a, 0xa9ab,
        0x5844, 0x4865, 0x7806, 0x6827, 0x18c0, 0x08e1, 0x3882, 0x28a3,
        0xcb7d, 0xdb5c, 0xeb3f, 0xfb1e, 0x8bf9, 0x9bd8, 0xabbb, 0xbb9a,
        0x4a75, 0x5a54, 0x6a37, 0x7a16, 0x0af1, 0x1ad0, 0x2ab3, 0x3a92,
        0xfd2e, 0xed0f, 0xdd6c, 0xcd4d, 0xbdaa, 0xad8b, 0x9de8, 0x8dc9,
        0x7c26, 0x6c07, 0x5c64, 0x4c45, 0x3ca2, 0x2c83, 0x1ce0, 0x0cc1,
        0xef1f, 0xff3e, 0xcf5d, 0xdf7c, 0xaf9b, 0xbfba, 0x8fd9, 0x9ff8,
        0x6e17, 0x7e36, 0x4e55, 0x5e74, 0x2e93, 0x3eb2, 0x0ed1, 0x1ef0,
    };
    uint16_t cksum = 0;
    for (uint16_t i = 0; i < len; i++) {
        cksum = (cksum << 8) ^ tab[((cksum >> 8) ^ buf[i]) & 0xFF];
    }
    return cksum;
}

// ─── V2 protocol: [0x02][len][payload...][CRC_H][CRC_L][0x03] ─────────────────

static void sendCommandV2(uart_port_t uart_num, V2_COMM_PACKET_ID command, int32_t value) {
    uint8_t payload[5];
    uint8_t payload_length = 0;

    if (command == V2_COMM_GET_VALUES) {
        payload[0] = V2_COMM_GET_VALUES;
        payload_length = 1;
    } else if (command == V2_COMM_SET_RPM) {
        payload[0] = V2_COMM_SET_RPM;
        payload[1] = (value >> 24) & 0xFF;
        payload[2] = (value >> 16) & 0xFF;
        payload[3] = (value >> 8)  & 0xFF;
        payload[4] = value         & 0xFF;
        payload_length = 5;
    } else {
        return;
    }

    uint8_t packet[64];
    packet[0] = 0x02;
    packet[1] = payload_length;
    memcpy(&packet[2], payload, payload_length);
    uint16_t crc = crc16_v2(payload, payload_length);
    packet[2 + payload_length] = (crc >> 8) & 0xFF;
    packet[3 + payload_length] = crc & 0xFF;
    packet[4 + payload_length] = 0x03;

    uart_write_bytes(uart_num, (const char*)packet, payload_length + 5);
}

// process_commandV2 receives the full framed packet (command[0]=0x02).
// command[2] is the command ID; total len includes header+tail+CRC.
static void process_commandV2(const uint8_t* command, uint8_t len, MotorTaskParams* params) {
    if (len < 6) return;
    if (command[0] != 0x02 || command[len - 1] != 0x03) return;

    uint8_t command_type = command[2];
    int motor_idx = (params->uart_num == UART_NUM_1) ? 0 : 1;

    if (command_type == V2_COMM_ROTOR_POSITION && len >= 10) {
        int32_t motor_pos = ((int32_t)command[3] << 24) | ((int32_t)command[4] << 16) |
                            ((int32_t)command[5] << 8)  |  command[6];
        float pos_rad = (float)motor_pos / 10000.0f * 3.14159265f / 180.0f;

        if (params->mutex != NULL) {
            if (xSemaphoreTake(params->mutex, (TickType_t)5) == pdTRUE) {
                params->encoder_data[motor_idx].position = pos_rad;
                xSemaphoreGive(params->mutex);
            }
        } else {
            params->encoder_data[motor_idx].position = pos_rad;
        }
        if (params->updated_flag) *(params->updated_flag) = true;

    } else if (command_type == V2_COMM_GET_VALUES && len >= 64) {
        int32_t motor_pos   = ((uint32_t)command[56] << 24) | ((uint32_t)command[57] << 16) |
                              ((uint32_t)command[58] << 8)  |  command[59];
        int32_t motor_speed = ((uint32_t)command[25] << 24) | ((uint32_t)command[26] << 16) |
                              ((uint32_t)command[27] << 8)  |  command[28];

        float pos_rad    = (float)motor_pos / 1000000.0f * 3.14159265f / 180.0f;
        float speed_rads = (float)motor_speed / RAD_TO_ERPM;

        if (params->mutex != NULL) {
            if (xSemaphoreTake(params->mutex, (TickType_t)5) == pdTRUE) {
                params->encoder_data[motor_idx].position = pos_rad;
                params->encoder_data[motor_idx].velocity = speed_rads;
                params->encoder_time = esp_timer_get_time() * 1000LL;
                xSemaphoreGive(params->mutex);
            }
        } else {
            params->encoder_data[motor_idx].position = pos_rad;
            params->encoder_data[motor_idx].velocity = speed_rads;
            params->encoder_time = esp_timer_get_time() * 1000LL;
        }
        if (params->updated_flag) *(params->updated_flag) = true;
    }
}

static int parseFeedbackV2(uint8_t* buf, uint8_t* remainder, int buf_len, int rem_len, MotorTaskParams* params) {
    int total = rem_len + buf_len;
    if (total <= 0) return 0;

    uint8_t parser[BUF_SIZE * 2];
    if (rem_len > 0) memcpy(parser, remainder, rem_len);
    memcpy(parser + rem_len, buf, buf_len);

    int i = 0;
    while (i < total) {
        if (parser[i] != 0x02) { i++; continue; }
        if (i + 1 >= total) break;

        uint8_t payload_length = parser[i + 1];
        if (payload_length > (BUF_SIZE - 5)) { i++; continue; }

        int pkt_len = payload_length + 5;
        if (i + pkt_len > total) break;
        if (parser[i + pkt_len - 1] != 0x03) { i++; continue; }

        uint16_t crc_recv = ((uint16_t)parser[i + 2 + payload_length] << 8) | parser[i + 3 + payload_length];
        if (crc_recv != crc16_v2(&parser[i + 2], payload_length)) { i++; continue; }

        process_commandV2(&parser[i], pkt_len, params);
        i += pkt_len;
    }

    int new_rem = 0;
    if (i < total) {
        new_rem = total - i;
        if (new_rem > BUF_SIZE) new_rem = BUF_SIZE;
        memmove(remainder, &parser[i], new_rem);
    }
    return new_rem;
}

// ─── V3 protocol: [0xAA][data_len][cmd+payload...][CRC_H][CRC_L][0xBB] ────────

static void sendCommandV3(uart_port_t uart_num, V3_COMM_PACKET_ID command, int32_t value) {
    uint8_t send_buf[12];
    int idx = 0;

    send_buf[idx++] = 0xAA;
    if (command == V3_COMM_GET_VALUES) {
        send_buf[idx++] = 1;
        send_buf[idx++] = (uint8_t)command;
        uint16_t crc = crc16_v3(&send_buf[2], 1);
        send_buf[idx++] = (crc >> 8) & 0xFF;
        send_buf[idx++] = crc & 0xFF;
    } else {
        send_buf[idx++] = 5;
        send_buf[idx++] = (uint8_t)command;
        send_buf[idx++] = (value >> 24) & 0xFF;
        send_buf[idx++] = (value >> 16) & 0xFF;
        send_buf[idx++] = (value >> 8)  & 0xFF;
        send_buf[idx++] = value         & 0xFF;
        uint16_t crc = crc16_v3(&send_buf[2], 5);
        send_buf[idx++] = (crc >> 8) & 0xFF;
        send_buf[idx++] = crc & 0xFF;
    }
    send_buf[idx++] = 0xBB;

    uart_write_bytes(uart_num, (const char*)send_buf, idx);
}

// process_commandV3 receives the data field only (command[0]=cmd_id, payload after).
// COMM_GET_VALUES response layout (data_len=73):
//   [23:26] motor_speed  int32 ERPM
//   [54:57] position     float32 deg big-endian (NaN when outer loop disabled)
static void process_commandV3(const uint8_t* command, uint8_t len, MotorTaskParams* params) {
    uint8_t cmd_id = command[0];
    int motor_idx = (params->uart_num == UART_NUM_1) ? 0 : 1;

    if (cmd_id == V3_COMM_GET_VALUES && len >= 58) {
        int32_t motor_speed = ((int32_t)command[23] << 24) | ((int32_t)command[24] << 16) |
                              ((int32_t)command[25] << 8)  |  (int32_t)command[26];
        float speed_rads = (float)motor_speed / RAD_TO_ERPM;

        uint32_t pos_raw = ((uint32_t)command[54] << 24) | ((uint32_t)command[55] << 16) |
                           ((uint32_t)command[56] << 8)  |  (uint32_t)command[57];
        float pos_float;
        memcpy(&pos_float, &pos_raw, 4);
        float pos_rad = isnan(pos_float) ? 0.0f : pos_float * (3.14159265f / 180.0f);

        if (params->mutex != NULL) {
            if (xSemaphoreTake(params->mutex, (TickType_t)10) == pdTRUE) {
                params->encoder_data[motor_idx].position = pos_rad;
                params->encoder_data[motor_idx].velocity = speed_rads;
                params->encoder_time = esp_timer_get_time() * 1000LL;
                xSemaphoreGive(params->mutex);
            }
        } else {
            params->encoder_data[motor_idx].position = pos_rad;
            params->encoder_data[motor_idx].velocity = speed_rads;
            params->encoder_time = esp_timer_get_time() * 1000LL;
        }
        if (params->updated_flag) *(params->updated_flag) = true;

    } else if (cmd_id == V3_COMM_ROTOR_POSITION && len >= 5) {
        uint32_t pos_raw = ((uint32_t)command[1] << 24) | ((uint32_t)command[2] << 16) |
                           ((uint32_t)command[3] << 8)  |  (uint32_t)command[4];
        float pos_float;
        memcpy(&pos_float, &pos_raw, 4);
        if (!isnan(pos_float)) {
            float pos_rad = pos_float * (3.14159265f / 180.0f);
            if (params->mutex != NULL) {
                if (xSemaphoreTake(params->mutex, (TickType_t)10) == pdTRUE) {
                    params->encoder_data[motor_idx].position = pos_rad;
                    params->encoder_time = esp_timer_get_time() * 1000LL;
                    xSemaphoreGive(params->mutex);
                }
            } else {
                params->encoder_data[motor_idx].position = pos_rad;
                params->encoder_time = esp_timer_get_time() * 1000LL;
            }
            if (params->updated_flag) *(params->updated_flag) = true;
        }
    }
}

static int parseFeedbackV3(uint8_t* buf, uint8_t* remainder, int buf_len, int rem_len, MotorTaskParams* params) {
    int total_len = rem_len + buf_len;
    uint8_t temp_buf[BUF_SIZE * 2];

    if (rem_len > 0) memcpy(temp_buf, remainder, rem_len);
    memcpy(temp_buf + rem_len, buf, buf_len);

    int i = 0;
    while (i < total_len) {
        if (temp_buf[i] != 0xAA) { i++; continue; }
        if (i + 2 > total_len) break;

        uint8_t data_len = temp_buf[i + 1];
        int pkt_size = 1 + 1 + data_len + 2 + 1; // 0xAA + len + data + CRC(2) + 0xBB

        if (i + pkt_size > total_len) break;
        if (temp_buf[i + pkt_size - 1] != 0xBB) { i++; continue; }

        uint16_t crc_recv = ((uint16_t)temp_buf[i + pkt_size - 3] << 8) | temp_buf[i + pkt_size - 2];
        uint16_t crc_calc = crc16_v3(&temp_buf[i + 2], data_len);

        if (crc_recv == crc_calc) {
            process_commandV3(&temp_buf[i + 2], data_len, params);
        }
        i += pkt_size;
    }

    int remaining = total_len - i;
    if (remaining > 0) memcpy(remainder, temp_buf + i, remaining);
    return remaining;
}

// ─── Public API ────────────────────────────────────────────────────────────────

void sendCommand(uart_port_t uart_num, MotorProtocol protocol, MotorCommand command, int32_t value) {
    if (protocol == MOTOR_PROTOCOL_V2) {
        V2_COMM_PACKET_ID cmd = (command == MOTOR_CMD_GET_VALUES) ? V2_COMM_GET_VALUES : V2_COMM_SET_RPM;
        sendCommandV2(uart_num, cmd, value);
    } else {
        V3_COMM_PACKET_ID cmd = (command == MOTOR_CMD_GET_VALUES) ? V3_COMM_GET_VALUES : V3_COMM_SET_RPM;
        sendCommandV3(uart_num, cmd, value);
    }
}

void motorFeedbackTask(void* pvParameters) {
    MotorTaskParams* params = (MotorTaskParams*)pvParameters;
    uart_port_t uart_num = params->uart_num;
    uint8_t buf[BUF_SIZE];
    uint8_t remainder[BUF_SIZE];
    int rem_length = 0;

    while (true) {
        int len = uart_read_bytes(uart_num, buf, BUF_SIZE, 50 / portTICK_PERIOD_MS);
        if (len > 0) {
            if (params->protocol == MOTOR_PROTOCOL_V2) {
                rem_length = parseFeedbackV2(buf, remainder, len, rem_length, params);
            } else {
                rem_length = parseFeedbackV3(buf, remainder, len, rem_length, params);
            }
        }
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }
}

void print_received_buf(const uint8_t* buf, int len) {
    for (int i = 0; i < len; i++) { Serial.print(buf[i], HEX); Serial.print(" "); }
    if (len > 0) Serial.println();
}

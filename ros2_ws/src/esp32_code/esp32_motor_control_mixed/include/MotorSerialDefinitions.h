#ifndef MotorSerialDefinitions_h
#define MotorSerialDefinitions_h

const float RAD_TO_ERPM = 192.3f * 60.0f / 2.0f / 3.14159265f;

typedef enum {
    MOTOR_PROTOCOL_V2 = 2,
    MOTOR_PROTOCOL_V3 = 3,
} MotorProtocol;

// Abstract commands used by the caller — protocol-agnostic
typedef enum {
    MOTOR_CMD_GET_VALUES,
    MOTOR_CMD_SET_RPM,
} MotorCommand;

// V2 protocol command IDs (sequential integer encoding)
typedef enum {
    V2_COMM_FW_VERSION        = 0,
    V2_COMM_GET_VALUES        = 4,
    V2_COMM_SET_DUTY          = 5,
    V2_COMM_SET_CURRENT       = 6,
    V2_COMM_SET_CURRENT_BRAKE = 7,
    V2_COMM_SET_RPM           = 8,
    V2_COMM_SET_POS           = 9,
    V2_COMM_SET_HANDBRAKE     = 10,
    V2_COMM_SET_DETECT        = 11,
    V2_COMM_ROTOR_POSITION    = 22,
    V2_COMM_GET_VALUES_SETUP  = 50,
    V2_COMM_SET_POS_SPD       = 91,
    V2_COMM_SET_POS_MULTI     = 92,
    V2_COMM_SET_POS_SINGLE    = 93,
    V2_COMM_SET_POS_UNLIMITED = 94,
    V2_COMM_SET_POS_ORIGIN    = 95,
} V2_COMM_PACKET_ID;

// V3 protocol command IDs (AK-series manual v3.2.0 hex encoding)
typedef enum {
    V3_COMM_FW_VERSION        = 0x41,
    V3_COMM_GET_VALUES        = 0x45,
    V3_COMM_SET_DUTY          = 0x46,
    V3_COMM_SET_CURRENT       = 0x47,
    V3_COMM_SET_CURRENT_BRAKE = 0x48,
    V3_COMM_SET_RPM           = 0x49,
    V3_COMM_SET_POS           = 0x4A,
    V3_COMM_SET_DETECT        = 0x4C,
    V3_COMM_ROTOR_POSITION    = 0x57,
    V3_COMM_SET_POS_SPD       = 0x3C,
    V3_COMM_SET_POS_ORIGIN    = 0x40,
} V3_COMM_PACKET_ID;

typedef enum {
    FAULT_CODE_NONE = 0,
    FAULT_CODE_OVER_VOLTAGE,
    FAULT_CODE_UNDER_VOLTAGE,
    FAULT_CODE_DRV,
    FAULT_CODE_ABS_OVER_CURRENT,
    FAULT_CODE_OVER_TEMP_FET,
    FAULT_CODE_OVER_TEMP_MOTOR,
    FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE,
    FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE,
    FAULT_CODE_MCU_UNDER_VOLTAGE,
    FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET,
    FAULT_CODE_ENCODER_SPI,
    FAULT_CODE_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE,
    FAULT_CODE_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE,
    FAULT_CODE_FLASH_CORRUPTION,
    FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_1,
    FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_2,
    FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_3,
    FAULT_CODE_UNBALANCED_CURRENTS,
} mc_fault_code;

#endif

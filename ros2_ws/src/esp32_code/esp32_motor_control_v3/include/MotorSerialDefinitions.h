#ifndef MotorSerialDefinitions_h
#define MotorSerialDefinitions_h

const float RAD_TO_ERPM = 192.3 * 60 / 2 / 3.14159265;

// V3.0 Command IDs per AK-series product manual v3.2.0
typedef enum {
    COMM_FW_VERSION      = 0x41,    // Firmware version
    COMM_GET_VALUES      = 0x45,    // Get all motor parameters (response data_len=73)
    COMM_SET_DUTY        = 0x46,    // Duty Cycle Mode  (value / 100000.0)
    COMM_SET_CURRENT     = 0x47,    // Current Loop Mode (value / 1000.0 A)
    COMM_SET_CURRENT_BRAKE = 0x48,  // Brake Current Mode
    COMM_SET_RPM         = 0x49,    // Velocity Loop Mode (ERPM int32)
    COMM_SET_POS         = 0x4A,    // Position Loop Mode (value / 1000000.0 deg)
    COMM_SET_DETECT      = 0x4C,    // Request rotor position feedback
    COMM_ROTOR_POSITION  = 0x57,    // Rotor position response (float32 deg)
    COMM_SET_POS_SPD     = 0x3C,    // Position-Velocity Loop (pos/1000 deg, ERPM, ERPM/s)
    COMM_SET_POS_ORIGIN  = 0x40,    // Set motor origin
} COMM_PACKET_ID;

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
    FAULT_CODE_FLASH_CORRUPT
} FAULT_CODE;

#endif
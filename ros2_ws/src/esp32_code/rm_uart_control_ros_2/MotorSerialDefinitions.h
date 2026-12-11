#ifndef MotorSerialDefinitions_h
#define MotorSerialDefinitions_h

const float RAD_TO_ERPM = 192.3*60/2/3.14;
typedef enum {
 COMM_FW_VERSION = 0,
 COMM_JUMP_TO_BOOTLOADER,
 COMM_ERASE_NEW_APP,
 COMM_WRITE_NEW_APP_DATA,
 COMM_GET_VALUES,// Get motor operating parameters
 COMM_SET_DUTY,// Motor operates in duty cycle mode
 
 
 COMM_SET_CURRENT, // Motor operates in current loop mode
 COMM_SET_CURRENT_BRAKE, // Motor operates in current brake mode
 COMM_SET_RPM,// Motor operates in speed loop mode
 COMM_SET_POS,// Motor operates in position loop mode
 
 
 COMM_SET_HANDBRAKE, // Motor operates in handbrake current loop mode
 COMM_SET_DETECT,// Motor real-time feedback current position command
 
 COMM_ROTOR_POSITION=22,// Motor feedback current position
 COMM_GET_VALUES_SETUP=50,// Motor single or multiple parameter acquisition command
 COMM_SET_POS_SPD=91,// Motor operates in position-speed loop mode
 COMM_SET_POS_MULTI=92,// Set motor motion to single-turn mode
 
 COMM_SET_POS_SINGLE=93, // Set motor motion to multi-turn mode, range ±100 turns
 COMM_SET_POS_UNLIMITED=94, // Reserved
 COMM_SET_POS_ORIGIN=95, // Set motor origin
 } COMM_PACKET_ID;

typedef enum {
 FAULT_CODE_NONE = 0,
 FAULT_CODE_OVER_VOLTAGE,// Overvoltage
 FAULT_CODE_UNDER_VOLTAGE,// Undervoltage
 FAULT_CODE_DRV,// Driver fault
 FAULT_CODE_ABS_OVER_CURRENT,// Motor overcurrent
 FAULT_CODE_OVER_TEMP_FET,// MOS overtemperature
 FAULT_CODE_OVER_TEMP_MOTOR,// Motor overtemperature
 FAULT_CODE_GATE_DRIVER_OVER_VOLTAGE,// Driver overvoltage
 FAULT_CODE_GATE_DRIVER_UNDER_VOLTAGE,//Driver undervoltage
 FAULT_CODE_MCU_UNDER_VOLTAGE,// MCU undervoltage
 FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET,// Undervoltage
 FAULT_CODE_ENCODER_SPI,// SPI encoder fault
 FAULT_CODE_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE,// Encoder below minimum
 FAULT_CODE_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE,//Encoder above maximum
 FAULT_CODE_FLASH_CORRUPTION,// Flash fault
 FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_1,// Current sampling channel 1 fault
 FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_2,// Current sampling channel 2 fault
 FAULT_CODE_HIGH_OFFSET_CURRENT_SENSOR_3,// Current sampling channel 3 fault
 FAULT_CODE_UNBALANCED_CURRENTS,// Unbalanced currents
 } mc_fault_code;
 #endif

std_msgs/Header header
# 0..5 for a specific motor, 255 for a controller/system level fault.
uint8 motor_index
uint8 fault_code
string code_name
bool active
string description

uint8 MOTOR_SYSTEM=255
uint8 CODE_DRIVER_UNCONFIGURED=1
uint8 CODE_DRIVER_FAULT=2
uint8 CODE_WATCHDOG=3
uint8 CODE_ESTOP=4
uint8 CODE_SERIAL_LINK=5
uint8 CODE_INVALID_COMMAND=6
uint8 CODE_UNKNOWN_STATE=7

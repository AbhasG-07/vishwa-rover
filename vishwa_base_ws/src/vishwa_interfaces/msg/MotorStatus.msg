std_msgs/Header header
uint8 state
string state_name
uint32 uptime_ms
uint16 watchdog_remaining_ms
uint16 watchdog_timeout_ms
uint16 command_timeout_ms
uint16 command_age_ms
uint8 enabled_mask
uint8 fault_mask
uint8 configured_mask
uint16 consecutive_errors
uint16 last_good_seq

uint8 STATE_BOOT_SAFE=0
uint8 STATE_ACTIVE=1
uint8 STATE_WATCHDOG_LATCHED=2
uint8 STATE_ESTOP_LATCHED=3
uint8 STATE_DRIVER_FAULT=4
# Synthetic state published by the ROS bridge, never by firmware.
uint8 STATE_OFFLINE=254
uint8 STATE_CONNECTING=255

uint8 FAULT_DRIVER_UNCONFIGURED=1
uint8 FAULT_DRIVER_FAULT=2
uint8 FAULT_WATCHDOG=4
uint8 FAULT_ESTOP=8
uint8 FAULT_SERIAL=16
uint8 FAULT_INVALID_COMMAND=32

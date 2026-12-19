std_msgs/Header header
uint32 firmware_timestamp_ms
uint64 sequence
# Logical pump state reported by the ESP32 (derived from the actual relay output state).
uint8 on_mask
# Relay GPIO output state reported by the ESP32.
uint8 relay_mask
uint8 fault_mask
uint8 configured_mask
uint8 esp32_state
uint8 estop_latched
uint8 watchdog_latched

uint8 FAULT_PUMP_UNCONFIGURED=1

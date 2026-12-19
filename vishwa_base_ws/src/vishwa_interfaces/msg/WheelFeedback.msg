std_msgs/Header header
uint64 sequence
# Milliseconds since Teensy boot, as reported by the firmware.
uint32 firmware_timestamp_ms
# Measured wheel speeds reported by the Teensy in ROS wheel convention (positive = forward).
float32[6] measured_rpm
int32[6] encoder_counts
int16[6] applied_duty_permille
# Bit i is set only when encoder i is physically configured and its measurement is valid.
uint8 encoder_valid_mask
uint8 enabled_mask

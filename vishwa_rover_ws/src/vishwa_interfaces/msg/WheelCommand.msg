std_msgs/Header header
uint64 sequence
# Desired wheel speeds in RPM. Positive means "drives the rover forward".
float64[6] target_rpm
# Signed open-loop feed-forward duty in permille (-1000..1000). Index 0..5 maps to the configured motors.
int16[6] duty_permille
# Bit i enables motor i. 0 means every motor output is disabled.
uint8 enable_mask

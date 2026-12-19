std_msgs/Header header
uint64 sequence
# 0 = all servos, 1..3 = individual servo channel.
uint8 servo_id
# 0 direct angle, 1..3 preset, 4 hold current target, 5 detach pulses, 6 move to configured safe angle(s).
uint8 command
float32 angle_deg

uint8 DIRECT_ANGLE=0
uint8 PRESET_1=1
uint8 PRESET_2=2
uint8 PRESET_3=3
uint8 HOLD=4
uint8 DETACH=5
uint8 SAFE=6

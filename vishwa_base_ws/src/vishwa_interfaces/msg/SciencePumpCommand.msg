std_msgs/Header header
uint64 sequence
# 0 = every pump, 1..5 = individual pump channel.
uint8 pump_id
# 0 = OFF, 1 = ON, 2 = ALL OFF (pump_id is ignored for ALL OFF).
uint8 action

uint8 ACTION_OFF=0
uint8 ACTION_ON=1
uint8 ACTION_ALL_OFF=2

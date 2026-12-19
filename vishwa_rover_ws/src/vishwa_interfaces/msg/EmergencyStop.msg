std_msgs/Header header
# Current asserted emergency-stop state. active implies motion is inhibited.
bool active
# A latched stop requires the explicit /rover/reset_emergency_stop service with confirm=true.
bool latched
string source
string reason
uint64 sequence

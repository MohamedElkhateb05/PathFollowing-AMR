# Debounced two-channel ultrasonic evidence (robot-relative, no world knowledge).
std_msgs/Header header
uint8 NONE=0
uint8 AHEAD=1          # both channels hit with consistent ranges -> object in the robot's own lane
uint8 LEFT_ONLY=2      # only the left channel hits -> object offset to the left (adjacent lane / edge)
uint8 RIGHT_ONLY=3
uint8 classification
float32 range_left     # latest valid range, +inf = no echo [m]
float32 range_right
bool left_fresh        # message age within limits and value valid
bool right_fresh
bool left_hit          # debounced range < trigger range
bool right_hit
float32 nearest        # min valid range of both channels
builtin_interfaces/Time onset   # time the current classification began (for freshness)

# Camera lane estimate in base_footprint (x fwd, y left). Robot pose relative to the lane
# bounded by the nearest tape line on each side.
std_msgs/Header header
bool valid
float32 confidence          # 0..1
float32 lateral_offset      # robot position w.r.t. lane centre, + = robot left of centre [m]
float32 heading_error       # robot heading w.r.t. lane direction, + = CCW [rad]
float32 lane_width          # measured boundary separation [m] (nominal if one line)
uint8 num_boundaries        # 0, 1 or 2 boundaries of the current lane seen
uint8 lines_left            # tape lines further left than the current lane's left boundary
uint8 lines_right           # tape lines further right than the current lane's right boundary
float32[] line_offsets      # lateral position of every detected line at x = 0 [m]

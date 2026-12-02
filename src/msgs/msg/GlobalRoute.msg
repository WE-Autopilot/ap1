uint8 UNKNOWN=0
uint8 STRAIGHT=1
uint8 LEFT=2
uint8 RIGHT=3
uint8 LANE_CHANGE_LEFT=4
uint8 LANE_CHANGE_RIGHT=5

std_msgs/Header header
uint64[] lanelet_ids
geometry_msgs/Point[] centerline
float32[] speed_limits
uint8 high_level_command
float32 distance_to_goal

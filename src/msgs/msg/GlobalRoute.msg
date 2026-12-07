uint8 UNKNOWN=0
uint8 STRAIGHT=1
uint8 LEFT=2
uint8 RIGHT=3
uint8 LANE_CHANGE_LEFT=4
uint8 LANE_CHANGE_RIGHT=5

# Route generation time and frame (map).
std_msgs/Header header
# Ordered Lanelet2 IDs along the active route.
uint64[] lanelet_ids
# Ordered full active route in metres, ending at the mission endpoint.
geometry_msgs/Point[] centerline
# Per-lanelet speed limits in m/s (1-to-1 with lanelet_ids).
float32[] speed_limits
# Upcoming high-level maneuver along the active route.
uint8 high_level_command
# Remaining arc-length distance to the mission goal in metres.
float32 distance_to_goal

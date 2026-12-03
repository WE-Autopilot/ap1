# Inference reference ego-state time and frame (base_link at that time).
std_msgs/Header header
# Untimed planar path samples in metres, with z = 0.
geometry_msgs/Point[20] spatial_path
# Planar waypoints in metres, with z = 0 and implicit offsets of 0.25 to 2.00 s.
geometry_msgs/Point[8] temporal_waypoints

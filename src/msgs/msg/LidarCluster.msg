# One LiDAR cluster. Frame and stamp come from the parent LidarClusterArray header.
# PROPOSED by Sam for Tygo's review (ap1_msgs owner).

uint32 id                          # index within this message; not tracked across frames

geometry_msgs/Point centroid       # mean of the cluster's points [m]
geometry_msgs/Point min_point      # axis-aligned bounding box corners [m]
geometry_msgs/Point max_point
float32 height                     # max_point.z - min_point.z [m], always >= the node's min_height (0.3)
uint32 point_count

sensor_msgs/PointCloud2 points     # the cluster's points (x, y, z float32), same header as the array

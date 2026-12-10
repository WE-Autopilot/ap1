# All LiDAR clusters from one scan. Published every scan, empty when nothing is found.
# PROPOSED by Sam for Tygo's review (ap1_msgs owner).

std_msgs/Header header             # stamp = lidar capture time, frame_id = base_link
LidarCluster[] clusters

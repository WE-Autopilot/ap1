# ap1_lidar_clustering

Clusters the non-ground LiDAR cloud and publishes the clusters for the corridor filter (#121)
and camera-LiDAR association (#90).

The clustering is Autoware Core's `autoware_euclidean_cluster_object_detector` algorithm,
ported unchanged. Autoware's node only publishes each cluster's centroid
(`DetectedObjects` with no points or size), and its headers aren't installed, so the 0.3 m
height filter and the per-cluster points association needs can't come from it directly.

## Interface

| | Topic (launch arg) | Type |
|---|---|---|
| In | `input_topic`, default `/ap1/perception/lidar/nonground` | `sensor_msgs/PointCloud2` in `base_link` (SensorDataQoS) |
| Out | `output_topic`, default `/ap1/perception/lidar/clusters` | `ap1_msgs/LidarClusterArray` (reliable, depth 1) |
| Debug | `/lidar_clustering/debug/clusters` | `PointCloud2` with `x, y, z, cluster_id` (only while subscribed) |

The output keeps the input header (lidar capture stamp and `frame_id`) and is published every
scan, empty when there are no clusters.

## Pipeline

1. Drop non-finite points, points outside `[min_z, max_z]` and points beyond `max_range`.
2. Cluster with `method`:
   - `voxel_grid` (default): voxel centroids clustered on the x/y plane, then every raw point
     gets its voxel's cluster. ~20 ms on a 70k-point cloud.
   - `euclidean`: `pcl::EuclideanClusterExtraction` on every point. Much slower on dense clouds.
3. Drop clusters with fewer than `min_cluster_size` or more than `max_cluster_size` points.
4. Drop clusters shorter than `min_height` (0.3 m).

Parameters are documented in `config/lidar_clustering.param.yaml`.

## Run

```bash
colcon build --packages-up-to ap1_lidar_clustering
source install/setup.bash
colcon test --packages-select ap1_lidar_clustering && colcon test-result --verbose

# With the KITTI bag and the z-threshold stand-in (until #88 lands):
ros2 bag play /ws/bags/kitti/2011_09_26_drive_0005 --clock --loop
ros2 launch ap1_lidar_clustering lidar_clustering.launch.py use_sim_time:=true \
  params_file:=$(ros2 pkg prefix ap1_lidar_clustering)/share/ap1_lidar_clustering/config/lidar_clustering_kitti_standin.param.yaml \
  input_topic:=<kitti lidar topic>

ros2 topic hz /ap1/perception/lidar/clusters   # must keep up with the 10 Hz lidar
```

In RViz, add a PointCloud2 display on `/lidar_clustering/debug/clusters` with
Color Transformer = Intensity and Channel Name = `cluster_id`.

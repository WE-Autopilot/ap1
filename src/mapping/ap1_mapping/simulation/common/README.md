[simulation](../README.md) · [recorder](../recorder/README.md) · [filter](../FILTER.md) · **common** · [config](../config/README.md) · [tests](../../../test/README.md)

# Common

Code both `record_bag.py` and `filter_bag.py` use. The filter reads what the
recorder wrote, so the two must agree on names, time format and the sensors'
layout; each of those lives here, once.

| Module | Does | Shared because |
|---|---|---|
| [carla_frames.py](carla_frames.py) | frame and topic names (`MAP_FRAME`, `VEHICLE_FRAME`, `ODOM_TOPIC`), stamp <-> nanoseconds, quaternions, CARLA -> ROS axes, bag topic metadata | the recorder writes ground truth on `ODOM_TOPIC` and mounts relative to `VEHICLE_FRAME`; the filter finds and renames exactly those |
| [sensor_config.py](sensor_config.py) | loads and checks the sensor configs; `beam_elevations`, `ring_max_range`, units | the recorder sets CARLA's beams from it, the filter snaps points to the same beams |

Neither stage runs ROS nodes: both read and write bag files directly.

## What the raw bag must contain

`record_bag.py` produces all of this. The filter can only remove and degrade
data, so CARLA has to produce at least what the real sensors do. Any other
recorder must meet the same requirements.

**LiDAR** (`sensor.lidar.ray_cast`)
- A beam within `beams.tolerance_deg` (0.1°) of every Airy Lite beam, which in
  practice means matching exactly: `channels=24`, `upper_fov=33.5`, `lower_fov=-11.5`.
- `rotation_frequency=10`, `range` ≥ 40.
- Horizontal resolution of 0.6° or finer: `points_per_second` ≥ 144,000 for 24
  channels (more is fine, the filter thins it).
- `noise_stddev=0` and `dropoff_general_rate=0`; the filter adds range noise.

**IMU** (`sensor.other.imu`)
- At least 100 Hz (`sensor_tick` ≤ 0.01). Faster input is decimated.
- All `noise_*` attributes 0; the filter adds all IMU errors.
- **Orientation in every message** (`orientation_covariance[0]` not -1).
  LIO-SAM needs a 9-axis IMU and fails without it. `sensor.other.imu` has no
  full orientation, so the recorder fills it from the sensor's transform (the
  CARLA ROS bridge does the same).

**World**: synchronous mode with `fixed_delta_seconds=0.01`. This gives the
100 Hz IMU and makes each lidar message a 36° slice of the rotation, which the
filter stitches into full sweeps. Per-point `time` comes from which tick a point
was in, so it has 10 ms resolution. At a 0.1 s tick each message is a whole
sweep with one time for every point, which LIO-SAM can't deskew (an error).

### Topics and frames

| Raw bag topic | Contents |
|---|---|
| `/carla/hero/lidar` | `sensor_msgs/PointCloud2` in ROS convention (x forward, y left, z up), frame `lidar_link` |
| `/carla/hero/imu` | `sensor_msgs/Imu` in ROS convention, frame `imu_link`, orientation filled in |
| `/carla/hero/odometry` | ground-truth `nav_msgs/Odometry`, child frame `carla_base_link` (optional) |
| `/tf` | ground truth, `carla_map → carla_base_link` (optional) |
| `/tf_static` | `carla_base_link → lidar_link` / `imu_link`, matching [config/mounts.yaml](../config/mounts.yaml) |
| `/clock` | sim time (dropped by the filter) |

| Filtered output | Value | Source |
|---|---|---|
| LiDAR topic / frame | `/sensing/lidar/pointcloud` / `lidar_link` | ICD (topic and Frames & Transforms page) |
| IMU topic / frame | `/sensing/imu/data` / `imu_link` | ICD (topic and Frames & Transforms page) |

The raw bag must use the same frame names as the configs' `frame_id`, and each
`frame_id` must be under the vehicle frame in `/tf_static`, or the output has no
transform for that sensor.

If the recorder uses other names, change `topics.input` in the configs and pass
`--vehicle-frame` / `--ground-truth-odom`; nothing else needs editing. The
filter turns `carla_base_link` into `base_link` and moves ground truth off `/tf`.

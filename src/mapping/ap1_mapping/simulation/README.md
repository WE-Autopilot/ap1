# Simulation

Records CARLA test drives and turns them into bags that look like they came from
the golf kart's sensors, so maps and LIO-SAM / NDT params carry over between sim
and real.

```
CARLA test drive ──record_bag.py──> raw bag ──filter_bag.py──> filtered bag ──> LIO-SAM / NDT
```

1. **[Record](recorder/README.md):** drive a closed loop in CARLA and save every
   10 ms of LiDAR, IMU and true pose into a **raw bag**.
2. **[Filter](FILTER.md):** turn the raw bag into a **filtered bag** that looks
   like the kart's real sensors, with ground truth set aside.

> **Shared by both steps:** code in [common/](common/README.md) (topic and frame
> names, timestamps, the LiDAR's beams) and settings in [config/](config/README.md)
> (recording, sensors, mounts).

3. **[Test](../../test/README.md):** `cd src/mapping && python3 -m pytest test` checks the
   route planner and the config handling (recording settings, sensor and mount
   configs, CARLA version matching). It needs no CARLA and no ROS, so run it after
   any change here.

Neither script runs ROS nodes: both read and write bag files directly.

## Quick start

With CARLA running:

```bash
source /opt/ros/jazzy/setup.bash
python3 -m pip install -r src/mapping/ap1_mapping/simulation/requirements.txt --break-system-packages  # once
ros2 run ap1_mapping record_bag --filter            # record, then filter -> *_raw and *_filtered
ros2 bag play /ws/bags/carla/<name>_filtered --clock    # play it into LIO-SAM
```

To build a map in one command (record, filter, LIO-SAM, summary), use
`ros2 run ap1_mapping map_carla`: see [the mapping README](../../README.md).

## Recording wheel speed (`--wheel-speed`)

Pass `--wheel-speed` to `record_bag` to also record `/ap1/actuation/speed`
(`ap1_msgs/msg/FloatStamped`) for dead reckoning:

```bash
# Inside the mapping-carla-dev container, after `colcon build --symlink-install` in /ws:
source /ws/install/setup.bash
ros2 run ap1_mapping record_bag --wheel-speed --filter
```

`--wheel-speed` requires the built `ap1_msgs` overlay (`/ws/install/setup.bash`).
The recorder averages the two rear wheels' angular speeds times their respective
radii and stamps the resulting signed m/s at about 20 Hz. `filter_bag` copies
this topic through alongside `/ground_truth/odometry`. Use `record_bag` directly
for a localization test drive so it does not also generate a new map.

## Replay dead reckoning (dev container)

Run dead reckoning against a filtered CARLA bag inside `all-dev-cpu` (see
[docker/README.md](../../../../docker/README.md#all-modules)), which mounts both
`src/localization` and `bags/` (`/ws/bags`):

```bash
# On the host, from the repo root:
docker compose up -d all-dev-cpu
```

Build the workspace once in the container shell (`docker compose exec all-dev-cpu bash`),
then start the dead-reckoning node:

```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
ros2 run ap1_localization dead_reckoning_node --ros-args -p use_sim_time:=true
```

Open a second shell in the same container (`docker compose exec all-dev-cpu bash`),
source the overlay, inspect the filtered bag, and play it:

```bash
source /ws/install/setup.bash
BAG=/ws/bags/carla/<name>_filtered
ros2 bag info "$BAG"
ros2 bag play "$BAG" --clock
```

The node takes `angular_velocity.z` in rad/s from `/sensing/imu/data`. It assumes
the IMU's yaw axis is aligned with `base_link`, as in [config/mounts.yaml](config/mounts.yaml).
The CARLA recorder's `--wheel-speed` option writes signed m/s to `/ap1/actuation/speed`
as `ap1_msgs/msg/FloatStamped`. If a bag uses the same message type on a different
topic, add `-r /ap1/actuation/speed:=/recorded/speed_topic` to the node command.

The first IMU sample starts the estimate at the origin. Each subsequent sample
advances it using the IMU timestamp and the latest wheel-speed sample at or before
that time. Translation pauses when wheel speed is missing or older than
`speed_timeout_s` (0.5 s by default), while yaw continues updating. Restart the
node before each replay to reset the estimate.

Use `ros2 run tf2_ros tf2_echo odom base_link --ros-args -p use_sim_time:=true`
in another container shell to inspect the transform. To measure dead-reckoning
drift, record `/tf` and `/ground_truth/odometry` during replay. Align the start
of the estimated and ground-truth paths in position and yaw, compare short
segments, and report the final position error and yaw drift. Use the bag's
ground-truth topic for the comparison and keep `/ground_truth/tf` separate from `/tf`.

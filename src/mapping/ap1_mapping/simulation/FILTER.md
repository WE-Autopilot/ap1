[simulation](README.md) · [recorder](recorder/README.md) · **filter** · [common](common/README.md) · [config](config/README.md) · [tests](../../test/README.md)

# Filter

`filter_bag.py` turns a raw CARLA bag into one LIO-SAM can't tell from a kart
recording: the kart's sensors (Airy Lite, CV7), ICD topic names, `base_link`,
and ground truth moved off `/tf`. It runs offline; CARLA isn't needed. Its input
must meet [what the raw bag must contain](common/README.md#what-the-raw-bag-must-contain);
the sensor configs it applies are described in [config/](config/README.md#adding-a-sensor).

The commands below use a bag name (naming: [recorder/](recorder/README.md#bag-names)):

```bash
BAG=/ws/bags/carla/2026-10-29_town01_airylite-v1_cv7ahrs-v1
```

## Running the filter

```bash
ros2 run ap1_mapping filter_bag ${BAG}_raw ${BAG}_filtered
```

| Flag | Meaning |
|---|---|
| `--lidar`, `--imu` | sensor configs; repeat to filter several. Only the sensors you pass are filtered. Default: the kart's |
| `--keep-raw` | keep the raw CARLA lidar/IMU topics in the output (otherwise dropped) |
| `--storage` | `mcap` by default, or `sqlite3` |
| `--vehicle-frame` | CARLA's vehicle frame, default `carla_base_link` |
| `--base-frame` | the vehicle frame's name in the output, default `base_link` |
| `--ground-truth-odom` | raw ground-truth odometry topic, default `/carla/hero/odometry` |

```bash
ros2 run ap1_mapping filter_bag ${BAG}_raw ${BAG}_filtered \
  --lidar src/mapping/ap1_mapping/simulation/config/front_lidar.yaml --lidar src/mapping/ap1_mapping/simulation/config/rear_lidar.yaml \
  --imu   src/mapping/ap1_mapping/simulation/config/cv7_ahrs.yaml
```

- Any other topic in the raw bag is copied through.
- Same bag + same `seed` in the configs = identical output.
- It prints a summary at the end (sweeps, points per sweep, IMU rates).
- Config typos, missing required keys, and wrong types or units are errors. So
  is a raw bag that doesn't meet [the requirements](common/README.md#what-the-raw-bag-must-contain);
  if that's found mid-run, delete the partial output. Missing ground truth only warns.

### What's in the filtered bag

The output is packaged like a kart recording, so LIO-SAM uses one config for both.

| Topic | Contents | In a real kart bag? |
|---|---|---|
| `/sensing/lidar/pointcloud` | sweeps, frame `lidar_link` | yes, same |
| `/sensing/imu/data` | IMU, frame `imu_link` | yes, same |
| `/tf_static` | `base_link → lidar_link`, `base_link → imu_link`, from `mounts.yaml` | yes, same |
| `/ground_truth/tf` | CARLA's true pose, `carla_map → base_link` | no; LIO-SAM ignores it |
| `/ground_truth/odometry` | CARLA's true pose as odometry | no; LIO-SAM ignores it |

There is no `/tf`: LIO-SAM itself publishes `map → odom → base_link`, so ground
truth is kept off `/tf` to avoid a conflict. Every message is stamped with
CARLA's sim time and `/clock` is dropped, which is why `ros2 bag info` shows
dates in 1970.

### Playing it back

With LIO-SAM, exactly like a real bag:

```bash
ros2 bag play ${BAG}_filtered --clock
```

To view it in rviz **without** LIO-SAM, plug ground truth into the TF tree and
use fixed frame `carla_map`:

```bash
ros2 bag play ${BAG}_filtered --clock --remap /ground_truth/tf:=/tf
```

Never use that remap while LIO-SAM runs: ground truth and LIO-SAM would both
claim to be `base_link`'s parent, and lookups would flip between them.

To compare with the raw data, filter with `--keep-raw`; the raw topics then sit
in the same bag with matching timestamps.

## What the filter does

Numbers are the default configs' values; each comes from the sensor's config.

**LiDAR**, per sweep:
1. Stitch CARLA's per-tick slices into one 10 Hz rotation.
2. Keep points beyond 0.1 m (blind zone), inside the horizontal FOV.
3. Snap each point to the nearest configured beam → `ring` (Airy Lite: 0 = lowest
   beam). Points not within tolerance of a beam are dropped. Then cap range per
   beam group: 40 m for channels 7–18, 30 m for the rest.
4. Keep at most one point per ring per 0.6° of azimuth.
5. Add Gaussian range noise along each ray, sized by the accuracy table for that
   point's channel and distance (optional dropout).
6. Scale intensity from CARLA's 0–1 to 0–255.
7. Publish on `/sensing/lidar/pointcloud` as `x y z intensity` (float32), `ring`
   (uint16), `time` (float32, seconds since the header stamp). This is the
   Velodyne-style layout LIO-SAM reads (`sensor: velodyne`).

**IMU**, per sample:
1. Decimate to 100 Hz.
2. Accel and gyro: add a turn-on bias (drawn once per run), a slowly drifting
   bias (first-order Gauss-Markov), and white noise.
3. Orientation: apply a slowly drifting roll/pitch/heading error to CARLA's
   orientation. Input without orientation is an error.
4. Set covariances from the datasheet.
5. Publish on `/sensing/imu/data`.

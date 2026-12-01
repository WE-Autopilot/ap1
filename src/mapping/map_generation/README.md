# Map generation

[mapping](../README.md) · [simulation](../simulation/README.md) · **map_generation**

Bag in, map out, for CARLA and kart bags alike. Run from the repo root with ROS
and the workspace sourced (the scripts check, they don't source for you).

| Script | Does |
|---|---|
| `map_bag.py` | **Maps any recorded bag** (sim or real): LIO-SAM, map, trajectories, summary. `--bag` is a path or a name in the recordings folder |
| `map_carla.py` | One command for a CARLA map: records and filters a drive into `~/WEAP/bags/carla/`, then maps it with `map_bag.py`. See [the mapping README](../README.md) |
| `run_lio_sam.py` | Runs LIO-SAM on one bag and saves the map and trajectories ([below](#bag-replay-and-map-save-script)). `map_bag.py` calls it |
| `summarize_run.py` | Prints keyframes, path lengths and map sizes for a run's `results/` folder. `map_bag.py` calls it |
| `lib/preflight.py` | Shared checks before anything slow: `require_ros`, `require_pkg`, `require_python_module`, `warn_low_disk`, `stop_leftovers`, `wait_for_exit` |

Tests: `python3 -m pytest src/mapping/map_generation/tests` (the launch-file
tests run only with ROS sourced).

## Recordings folder

```
~/WEAP/bags/               ($AP1_BAGS to use another folder)
├── carla/<date>_<time>_<town>[_short]_raw / _filtered    ← map_carla.py / record_bag.py
└── kart/<date>_<route>                                    ← recorded on the kart, copied here
~/WEAP/maps/<date>_<time>_<name>/                          ← one folder per mapping run
```

```bash
src/mapping/map_generation/map_bag.py --bag carla/2026-12-01_1430_town01_short_filtered
src/mapping/map_generation/map_bag.py --bag kart/2026-12-05_campus --mounts src/mapping/config/mounts_kart.yaml
```

Each run folder keeps the `lio_sam_params.yaml` and `mounts.yaml` it used,
`run.log`, and `results/` (map, TUM trajectories, `lio_sam.log`).

## Sensor mounts come from a YAML file, not the bag

LIO-SAM needs where each sensor sits on the kart (`base_link -> lidar_link`,
`base_link -> imu_link`) on `/tf_static`. `map_bag.py --mounts <yaml>` has the
launch file publish them (one `static_transform_publisher` per entry) and plays
the bag **without** its own `/tf_static`, so the YAML is the only source:

- kart bags don't need `/tf_static` recorded;
- after measuring the mounts properly, re-map old bags with the corrected YAML,
  no re-recording.

| Setup | Mounts file |
|---|---|
| CARLA | `simulation/config/mounts.yaml` (also places the sensors in CARLA) |
| Kart | `config/mounts_kart.yaml`: **placeholder `[est]` values**, replace with measured / CAD numbers |

LIO-SAM's params repeat the mounts as `extrinsicTrans` / `extrinsicRot` (the
IMU's position in the LiDAR frame): update them by hand when the mounts change.

## Kart bag contract

What a bag recorded on the kart needs so `map_bag.py` can map it:

| Requirement | Why |
|---|---|
| LiDAR on `/sensing/lidar/pointcloud`, IMU on `/sensing/imu/data` (ICD names) | The topics in the LIO-SAM params. The drivers publish ICD names; nothing renames them |
| Point clouds with per-point `ring` and `time` (Velodyne layout) | LIO-SAM's range image and deskewing. **Open:** the RoboSense driver's fields may differ; to be checked when the kart's drivers are set up |
| IMU with orientation (9-axis), at a steady high rate (CARLA bags: 100 Hz) | LIO-SAM's IMU preintegration and initial attitude |
| Start and end standing still for a couple of seconds | IMU initialisation |
| A closed loop (end where you started) | Loop closure, and a meaningful end-to-end check |
| `/tf_static` **not** required | Mounts come from `config/mounts_kart.yaml` |
| No ground truth needed | `map_bag.py` skips the comparison when there's no `/ground_truth/odometry` |

The kart also needs its own LIO-SAM params (`config/lio_sam_kart.yaml`, not
written yet): same structure as `lio_sam_carla.yaml`, with the kart's
extrinsics, gravity and ranges. Pass it with `--params`.

Kart bags go straight to `map_bag.py`; there's no `map_kart.py`, because the
kart has no record + filter step (its drivers already publish ICD topics).

**To do, once the kart's drivers and bringup run:**
- a kart recording helper (e.g. `record_kart.py`): `ros2 bag record` of exactly
  the contract's topics into `~/WEAP/bags/kart/<date>_<name>`;
- a `--setup kart` shortcut on `map_bag.py` that picks `lio_sam_kart.yaml` and
  `mounts_kart.yaml`, once the kart params exist.

## Bag Replay and Map Save script 

`run_lio_sam.py` uses args to run either a) paper bag or b) carla bag
using lio_sam and saves pcd map files, a log file, and .tum
trajectory files to the specified output directory.

Example use A (Paper dataset):
```bash
python3 src/mapping/map_generation/run_lio_sam.py \
    --bag <path>/paper_dataset \
    --params <path>/config/params.yaml \
    --rate 0.5 \
    --output <path>/results
```

Example use B (CARLA filtered bag, mounts from a YAML file instead of the bag):
```bash
python3 src/mapping/map_generation/run_lio_sam.py \
    --bag <path>/<bag>_filtered \
    --params src/mapping/config/lio_sam_carla.yaml \
    --launch-pkg ap1_mapping \
    --launch-file lio_sam_carla.launch.py \
    --mounts src/mapping/simulation/config/mounts.yaml \
    --rate 0.5 \
    --output <path>/results \
    --ground-truth
```

Note: Both configuration files have `savePCD: true` (LIO-SAM saves the map a second time on shutdown (harmless, just slower)).

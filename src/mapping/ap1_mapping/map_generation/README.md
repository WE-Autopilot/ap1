# Map generation

[mapping](../../README.md) · [simulation](../simulation/README.md) · **map_generation**

Bag in, map out, for CARLA and kart bags alike. Each tool is a `ros2 run
ap1_mapping <name>` command (installed by `setup.py`), usable from any folder
with ROS and the workspace sourced (the tools check, they don't source for you).
They start each other by module name (`python -m ap1_mapping.…`), never by file path.

The usual place to run them is the mapping Docker image, where LIO-SAM is already
built and the folders below are the repo's `bags/` and `maps/`: see
[docker/README.md, Mapping](../../../../docker/README.md#mapping).

| Command (module) | Does |
|---|---|
| `map_bag` (`map_bag.py`) | **Maps any recorded bag** (sim or real): LIO-SAM, map, trajectories, summary. `--bag` is a path or a name in the recordings folder |
| `map_carla` (`map_carla.py`) | One command for a CARLA map: records and filters a drive into `bags/carla/` (`$AP1_BAGS/carla`), then maps it with `map_bag`. See [the mapping README](../../README.md) |
| `run_lio_sam` (`run_lio_sam.py`) | Runs LIO-SAM on one bag and saves the map and trajectories ([below](#bag-replay-and-map-save-script)). `map_bag` calls it |
| `summarize_run` (`summarize_run.py`) | Prints keyframes, path lengths and map sizes for a run's `results/` folder. `map_bag` calls it |
| `evaluate_run` (`evaluate_run.py`) | **How accurate was LIO-SAM?** Compares a run with CARLA's ground truth ([below](#evaluation)). `map_bag` calls it |
| (`preflight.py`, a module) | Shared checks before anything slow: `require_ros`, `require_pkg`, `require_python_module`, `warn_low_disk`, `stop_leftovers`, `wait_for_exit` |

Tests: `cd src/mapping && python3 -m pytest test` (the launch-file
tests run only with ROS sourced).

## Recordings folder

```
bags/                      (the repo's; /ws/bags in the containers = $AP1_BAGS)
├── carla/<date>_<time>_<town>[_short]_raw / _filtered    ← map_carla.py / record_bag.py
└── kart/<date>_<route>                                    ← recorded on the kart, copied here
maps/<date>_<time>_<name>/                                 ← one folder per mapping run
                           (the repo's; /ws/maps in the containers = $AP1_MAPS)
```

```bash
ros2 run ap1_mapping map_bag --bag carla/2026-12-01_1430_town01_short_filtered
ros2 run ap1_mapping map_bag --bag kart/2026-12-05_campus \
    --mounts $(ros2 pkg prefix ap1_mapping)/share/ap1_mapping/config/mounts_kart.yaml
```

Each run folder keeps the `lio_sam_params.yaml` and `mounts.yaml` it used,
`run.log`, and `results/` (map, TUM trajectories, `lio_sam.log`).

## Sensor mounts come from a YAML file, not the bag

LIO-SAM needs where each sensor sits on the kart (`base_link -> lidar_link`,
`base_link -> imu_link`) on `/tf_static`. `map_bag --mounts <yaml>` has the
launch file publish them (one `static_transform_publisher` per entry) and plays
the bag **without** its own `/tf_static`, so the YAML is the only source:

- kart bags don't need `/tf_static` recorded;
- after measuring the mounts properly, re-map old bags with the corrected YAML,
  no re-recording.

| Setup | Mounts file |
|---|---|
| CARLA | `ap1_mapping/simulation/config/mounts.yaml` (also places the sensors in CARLA; the default) |
| Kart | `config/mounts_kart.yaml` (installed to `share/ap1_mapping/config/`): **placeholder `[est]` values**, replace with measured / CAD numbers |

LIO-SAM's params repeat the mounts as `extrinsicTrans` / `extrinsicRot` (the
IMU's position in the LiDAR frame): update them by hand when the mounts change.

## Evaluation

After mapping a bag with ground truth (CARLA only), `map_bag` writes `results/eval/`:

| File | What's in it |
|---|---|
| `metrics.json` | RMSE in xy (best fit, also split into forward/back and sideways, and first pose), end-to-end error, time per scan, CPU and memory per LIO-SAM node |
| `overlay.png` | LIO-SAM's paths on top of the real one, pinned at the start and best fit |
| `error.png` | the error over the drive |

To redo it for an existing run, without mapping again:

```bash
ros2 run ap1_mapping evaluate_run <run folder>/results
```

Runs mapped before #162 are refused: their paths follow the lidar, not base_link. Map the bag again.

What the numbers mean and why we chose them: [ADR 0001](../../adr/0001-lio-sam-evaluation.md).

## Kart bag contract

What a bag recorded on the kart needs so `map_bag` can map it:

| Requirement | Why |
|---|---|
| LiDAR on `/sensing/lidar/pointcloud`, IMU on `/sensing/imu/data` (ICD names) | The topics in the LIO-SAM params. The drivers publish ICD names; nothing renames them |
| Point clouds with per-point `ring` and `time` (Velodyne layout) | LIO-SAM's range image and deskewing. **Open:** the RoboSense driver's fields may differ; to be checked when the kart's drivers are set up |
| IMU with orientation (9-axis), at a steady high rate (CARLA bags: 100 Hz) | LIO-SAM's IMU preintegration and initial attitude |
| Start and end standing still for a couple of seconds | IMU initialisation |
| A closed loop (end where you started) | Loop closure, and a meaningful end-to-end check |
| `/tf_static` **not** required | Mounts come from `config/mounts_kart.yaml` |
| No ground truth needed | `map_bag` skips the comparison when there's no `/ground_truth/odometry` |

The kart also needs its own LIO-SAM params (`config/lio_sam_kart.yaml`, not
written yet): same structure as `lio_sam_carla.yaml`, with the kart's
extrinsics, gravity and ranges. Pass it with `--params`.

Kart bags go straight to `map_bag`; there's no `map_kart`, because the
kart has no record + filter step (its drivers already publish ICD topics).

**To do, once the kart's drivers and bringup run:**
- a kart recording helper (e.g. `record_kart.py`): `ros2 bag record` of exactly
  the contract's topics into `bags/kart/<date>_<name>`;
- a `--setup kart` shortcut on `map_bag` that picks `lio_sam_kart.yaml` and
  `mounts_kart.yaml`, once the kart params exist.

## Bag Replay and Map Save script 

`run_lio_sam.py` uses args to run either a) paper bag or b) carla bag
using lio_sam and saves pcd map files, a log file, .tum trajectory
files, and the time per scan and CPU (.csv) to the specified output directory.

Example use A (Paper dataset):
```bash
ros2 run ap1_mapping run_lio_sam \
    --bag <path>/paper_dataset \
    --params <path>/config/params.yaml \
    --rate 0.5 \
    --output <path>/results
```

Example use B (CARLA filtered bag, mounts from a YAML file instead of the bag):
```bash
ros2 run ap1_mapping run_lio_sam \
    --bag <path>/<bag>_filtered \
    --params $(ros2 pkg prefix ap1_mapping)/share/ap1_mapping/config/lio_sam_carla.yaml \
    --launch-pkg ap1_mapping \
    --launch-file lio_sam_carla.launch.py \
    --mounts src/mapping/ap1_mapping/simulation/config/mounts.yaml \   # from the repo root
    --rate 0.5 \
    --output <path>/results \
    --ground-truth
```

Note: Both configuration files have `savePCD: true` (LIO-SAM saves the map a second time on shutdown (harmless, just slower)).

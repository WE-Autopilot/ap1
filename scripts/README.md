# Scripts

## Mapping

| Script | Does |
|---|---|
| `map_carla.sh` | One command for a CARLA map: checks the setup, records and filters a drive (or takes `--bag`), runs LIO-SAM, prints a summary. See [src/mapping/README.md](../src/mapping/README.md) |
| `run_lio_sam.py` | Runs LIO-SAM on one bag and saves the map and trajectories ([below](#bag-replay-and-map-save-script)). `map_carla.sh` calls it |
| `summarize_run.py` | Prints keyframes, path lengths and map sizes for a run's `results/` folder. `map_carla.sh` calls it |
| `lib/preflight.sh` | Shared checks to `source` before anything slow: `source_ros`, `require_pkg`, `require_python_module`, `warn_low_disk`, `stop_leftovers`, `wait_for_exit` |

## Other

`perception_setup.sh` is for getting perceptions dependencies in order. If on a fresh machine run it. Must be ubuntu.

## Software smoke test

`software_smoke_test.sh` validates the AP1 software stack up to the hardware
boundary using synthetic inputs:

```bash
AP1_WORKSPACE=~/weap/ap1 ./scripts/software_smoke_test.sh
```

It checks that these topics publish at least once:

```text
/ap1/mapping/odometer
/ap1/mapping/entities
/ap1/mapping/lanes
/ap1/planning/target_path
/ap1/control/motor_power
/ap1/control/turn_angle
```

This requires the software smoke-test PRs that add synthetic perception,
synthetic odometry, synthetic actuation feedback, and full-system launch flags.

## RealSense IMU bag summary

`realsense_imu_bag_summary.py` summarizes accel/gyro streams in a RealSense
`.bag` file:

```bash
cd ~/weap/ap1/src/perception
.venv/bin/python ~/weap/ap1/scripts/realsense_imu_bag_summary.py \
  /mnt/c/Users/LukeB/Downloads/20260323_151704.bag
```

The `20260323_151704.bag` recording is motion-only. It can validate accel/gyro
sample counts, timestamps, axes, bias, and IMU fusion experiments. It cannot
exercise RGB/depth perception, lanes, entities, or point-cloud projection.

Current blocker: `realsense2_camera` can fail on IMU-only bags with
`No known base_stream found for transformations`, so use `pyrealsense2`
directly until AP1 has a dedicated IMU bag publisher or IMU-to-odometry fusion
node.

## Bag Replay and Map Save script 

`run_lio_sam.py` uses args to run either a) paper bag or b) carla bag
using lio_sam and saves pcd map files, a log file, and .tum
trajectory files to the specified output directory.

Example use A (Paper dataset):
```bash
python3 scripts/run_lio_sam.py \
    --bag <path>/paper_dataset \
    --params <path>/config/params.yaml \
    --rate 0.5 \
    --output <path>/results
```

Example use B (CARLA filtered bag):
```bash
python3 scripts/run_lio_sam.py \
    --bag <path>/<bag>_filtered \
    --params src/mapping/config/lio_sam_carla.yaml \
    --launch-pkg ap1_mapping \
    --launch-file lio_sam_carla.launch.py \
    --rate 0.5 \
    --output <path>/results \
    --ground-truth
```

Note: Both configuration files have `savePCD: true` (LIO-SAM saves the map a second time on shutdown (harmless, just slower)).

# Scripts

## Mapping

| Script | Does |
|---|---|
| `map_carla.sh` | One command for a CARLA map: checks the setup, records and filters a drive (or takes `--bag`), runs LIO-SAM, prints a summary. See [src/mapping/README.md](../src/mapping/README.md) |
| `run_lio_sam.py` | Runs LIO-SAM on one bag and saves the map and trajectories ([below](#bag-replay-and-map-save-script)). `map_carla.sh` calls it |
| `summarize_run.py` | Prints keyframes, path lengths and map sizes for a run's `results/` folder. `map_carla.sh` calls it |
| `lib/preflight.sh` | Shared checks to `source` before anything slow: `source_ros`, `require_pkg`, `require_python_module`, `warn_low_disk`, `stop_leftovers`, `wait_for_exit` |

## Other

## Software smoke test

`software_smoke_test.sh` runs a headless end-to-end AP1.26 ICD check of the PnC stack (`global_router_node`, `plant2_node` in `mock` mode, `trajectory_node`, `ap1_control`) against the checked-in routing map fixture using `synthetic_pnc_stimulus.py` (no CARLA or hardware required).

Build the workspace first (`colcon build --packages-up-to ap1_bringup ap1_planning ap1_control`), then run:

```bash
./scripts/software_smoke_test.sh
```

Optional overrides: `AP1_WORKSPACE`, `AP1_SMOKE_LOG_DIR` (default `/tmp/ap1-smoke`), `AP1_SMOKE_TIMEOUT_SEC` (default `25`), `AP1_SMOKE_MAP_BUNDLE_DIR`.

It verifies all 6 AP1.26 ICD outputs (`/ap1/planning/route`, `/ap1/planning/candidate_path`, `/ap1/planning/trajectory`, `/ap1/planning/diagnostics`, `/ap1/control/command`, `/ap1/control/diagnostics`) plus the `DRIVE -> HOLD_STOP` transition.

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

[simulation](../ap1_mapping/simulation/README.md) · [recorder](../ap1_mapping/simulation/recorder/README.md) · [filter](../ap1_mapping/simulation/FILTER.md) · [common](../ap1_mapping/simulation/common/README.md) · [config](../ap1_mapping/simulation/config/README.md) · [map_generation](../ap1_mapping/map_generation/README.md) · **tests**

# Tests

```bash
cd src/mapping && python3 -m pytest test
```

Run from `src/mapping/` so `ap1_mapping` is importable straight from the source
(`python3 -m` puts the current folder on the import path); no build needed. No
CARLA needed. The launch-file tests run only with ROS sourced (skipped otherwise).

| File | Covers |
|---|---|
| [test_route.py](test_route.py) | the road graph, loop planner and follower (`simulation/recorder/route.py`) |
| [test_recording_settings.py](test_recording_settings.py) | `recording.yaml` + flag overrides, sensor/mount config checks, CARLA version matching, lidar attributes |
| [test_map_bag.py](test_map_bag.py) | `map_bag`: bag lookup in the recordings folder, ground-truth detection, the LIO-SAM command, the shipped mounts files, moving the map to base_link at t=0, evaluating only with ground truth |
| [test_evaluate_run.py](test_evaluate_run.py) | `evaluate_run`: pairing by time, both alignments, RMSE, end-to-end, the report and plots |
| [test_run_lio_sam_timing.py](test_run_lio_sam_timing.py) | `run_lio_sam`: time per scan and CPU recording (needs ROS and LIO-SAM) |
| [test_launch_mounts.py](test_launch_mounts.py) | the launch file's mounts YAML → `static_transform_publisher` arguments (needs ROS) |

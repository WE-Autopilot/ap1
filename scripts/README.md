# Scripts

Mapping scripts moved to [src/mapping/ap1_mapping/map_generation/](../src/mapping/ap1_mapping/map_generation/README.md).

## Other

## RealSense IMU bag summary

`realsense_imu_bag_summary.py` summarizes accel/gyro streams in a RealSense
`.bag` file:

It needs `pyrealsense2`, which isn't in the images; in a dev container:

```bash
pip install pyrealsense2 --break-system-packages
python3 scripts/realsense_imu_bag_summary.py bags/20260323_151704.bag
```

The `20260323_151704.bag` recording is motion-only. It can validate accel/gyro
sample counts, timestamps, axes, bias, and IMU fusion experiments. It cannot
exercise RGB/depth perception, lanes, entities, or point-cloud projection.

Current blocker: `realsense2_camera` can fail on IMU-only bags with
`No known base_stream found for transformations`, so use `pyrealsense2`
directly until AP1 has a dedicated IMU bag publisher or IMU-to-odometry fusion
node.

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
ros2 bag play ~/WEAP/bags/carla/<name>_filtered --clock    # play it into LIO-SAM
```

To build a map in one command (record, filter, LIO-SAM, summary), use
`ros2 run ap1_mapping map_carla`: see [the mapping README](../../README.md).

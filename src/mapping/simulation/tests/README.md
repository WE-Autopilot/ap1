[simulation](../README.md) · [recorder](../recorder/README.md) · [filter](../FILTER.md) · [common](../common/README.md) · [config](../config/README.md) · **tests**

# Tests

```bash
python3 -m pytest src/mapping/simulation/tests
```

No CARLA or ROS needed. [conftest.py](conftest.py) puts `simulation/` on the
import path, as running a script from there does, so tests import
`common.*`, `recorder.*` and `record_bag` the same way the scripts do.

| File | Covers |
|---|---|
| [test_route.py](test_route.py) | the road graph, loop planner and follower (`recorder/route.py`) |
| [test_recording_settings.py](test_recording_settings.py) | `recording.yaml` + flag overrides, sensor/mount config checks, CARLA version matching, lidar attributes |

[simulation](../README.md) · **recorder** · [filter](../FILTER.md) · [common](../common/README.md) · [config](../config/README.md) · [tests](../../../test/README.md)

# Recorder

Everything about `record_bag.py`: running it, and the helper modules in this
folder that only the recorder uses. What the raw bag must contain (the contract
with the filter) is in [common/](../common/README.md#what-the-raw-bag-must-contain);
sensor and recording settings are in [config/](../config/README.md).

| Module | Does |
|---|---|
| [carla_connection.py](carla_connection.py) | connect to CARLA (client/server version check), load the map, synchronous mode |
| [route.py](route.py) | road graph, loop planner, pure-pursuit follower (no CARLA needed) |
| [carla_sensors.py](carla_sensors.py) | builds the CARLA lidar/IMU from the sensor configs, at the mount poses |
| [bag_writer.py](bag_writer.py) | writes each tick's messages into the raw bag |

`record_bag.py` itself holds the command-line options and the tick loop;
driving, sensors and recording stay in that one loop, which keeps every LiDAR
slice in step with the IMU.

## Bag names

Bags stay out of Git, in the repo's `bags/carla/` (`$AP1_BAGS/carla`, i.e.
`/ws/bags/carla` in the containers), or `--bag-dir`. Names are
`<date>_<map>_<lidar>-v<N>_<imu>-v<N>[_short]_<raw|filtered>`, where each sensor
is its config's file name (underscores dropped) and `N` is its `version`, e.g.
`2026-10-29_town01_airylite-v1_cv7ahrs-v1_raw`.

## Recording a raw bag

```bash
ros2 run ap1_mapping record_bag                # drive every road of Town01
ros2 run ap1_mapping record_bag --short        # smallest closed loop through the spawn point
ros2 run ap1_mapping record_bag --filter       # also write the _filtered bag
```

Driving and recording settings are in [config/recording.yaml](../config/recording.yaml).
Each has a flag that overrides it for one run, such as `--map Town02`:
`--map`, `--spawn-point`, `--vehicle`, `--tick-s`, `--speed-kmh`, `--settle-s`,
`--still-s`, `--lookahead-m`, `--max-off-route-m`, `--stuck-s`, `--sensor-timeout-s`,
`--lidar-oversample`, `--lidar-range-m` and `--bag-dir`. Use `--config`
to swap in a whole other settings file. Other flags:

| Flag | Default | Meaning |
|---|---|---|
| `--short` | off | only the smallest closed loop through the spawn point (adds `_short` to the bag name) |
| `--lidar`, `--imu` | the kart's | sensor configs, the same ones the filter uses |
| `--mounts` | the kart's | [mount poses](../config/mounts.yaml) |
| `--host`, `--port` | `$CARLA_HOST` or `localhost`, `2000` | CARLA server; ports 2000 and 2001 must both be reachable |
| `--out` | `<bag_dir>/<name>_raw` | raw bag path (`--out` paths get no `_short` suffix) |
| `--filter` | off | run `filter_bag.py` afterwards |
| `--wheel-speed` | off | record `/ap1/actuation/speed` (`ap1_msgs/msg/FloatStamped`) for dead reckoning; see [simulation/README.md](../README.md#recording-wheel-speed---wheel-speed) |

- **Setup.** Install the packages in [requirements.txt](../requirements.txt). The
  `carla` client must match the server's version; the recorder checks at startup
  and tells you which version to install if they differ.
- **CARLA on Windows, recorder in WSL.** By default WSL has its own network, so
  `localhost` doesn't reach Windows. To make it work, turn on mirrored networking
  (Windows 11 22H2 or later) by adding this to `C:\Users\<you>\.wslconfig`, then
  run `wsl --shutdown` from Windows and reopen WSL:

  ```ini
  [wsl2]
  networkingMode=mirrored
  ```

- **Passing the IP instead.** Without mirrored networking, or with CARLA on
  another machine, give the server's IP with `--host` (or set `$CARLA_HOST`):

  ```bash
  # CARLA on this PC's Windows, recorder in WSL. The IP can change when WSL restarts.
  ros2 run ap1_mapping record_bag --host "$(ip route show default | awk '{print $3}')"

  # CARLA over Tailscale. Run `tailscale ip -4` on the CARLA machine to get its IP.
  ros2 run ap1_mapping record_bag --host <tailscale-ip>
  ```

- **Route.** Plans a loop through every road (one direction each) that ends at
  the spawn point, so LIO-SAM's loop closure triggers. `--short` skips the
  extra roads. The drive is the same every run, at `speed_kmh` (10 km/h).
- **While recording.** The car stands still for `still_s` (2 s) at both ends (LIO-SAM's IMU
  init). The server window's camera follows from 40 m up. Progress is printed,
  and at the end the top speed.
- **Stopping early.** Ctrl+C, getting stuck, or leaving the route keeps the bag
  up to that point but exits with an error, because the bag doesn't return to
  the start.
- **Speed.** The synchronous sim can run slower than real time (about a third
  over Tailscale), so allow for that. Playback is at real driving speed.
- **Lidar rays.** It casts `lidar_oversample` (2) times the rays the config's resolution needs. At
  exactly the minimum the rays land on the filter's azimuth bin edges and some
  sweeps come out short.

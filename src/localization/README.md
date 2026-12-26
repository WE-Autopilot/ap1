# ap1_localization

Turns LiDAR, IMU and wheel speed into the car's pose on the prior map:
`/ap1/localization/pose` (`geometry_msgs/PoseWithCovarianceStamped`, frame `map`,
ICD #11) and the `map → odom → base_link` TF tree (ICD #12). Design: Localization (5.4).

## Nodes

| Node | What it does |
|---|---|
| `speed_to_twist_node` | Adapts `/ap1/actuation/speed` (`FloatStamped`) to `TwistWithCovarianceStamped` in `base_link` (`vx = speed`, `vy = 0`) for the EKF |
| `robot_localization` `ekf_node` | Default `odom → base_link` at 100 Hz (`config/ekf_odom.yaml`), fusing IMU yaw rate + wheel speed twist (apt package, not built here) |
| `dead_reckoning_node` | ML-39 `odom → base_link` dead-reckoning baseline, selectable with `odom_source:=dead_reckoning` (or `--odom-source dead_reckoning`) for comparison |
| `ndt_tf_relay` | Feeds Autoware NDT one scan at a time with a TF-based guess, turns each match into `map → odom`. Seeds the first pose from CARLA ground truth (sim only for now). |
| `localization_node` | Republishes NDT's pose on `/ap1/localization/pose` |
| `ndt_health_node` | Tells P&C when to trust the pose, on `/ap1/localization/health` (see below) |
| Autoware `ndt_scan_matcher`, `pointcloud_map_loader` | Scan matching and the map (apt packages, not built here) |

## Launch files

| File | Starts |
|---|---|
| `localization.launch.py` | Everything above, plus static sensor TFs when `mounts_file` is set |
| `ndt_sim.launch.py` | Map loader, NDT, the relay and the health node (included by the main launch) |
| `map_loader.launch.py` | Just the map |
| `ndt_bag_test.launch.py` | The main launch + bag playback + recording, for the bag test below |

## Health

`/ap1/localization/health` (`diagnostic_msgs/DiagnosticArray`, 10 Hz, ICD #14) has one status,
`localization: ndt`. A scan is good when its NVTL is at least `nvtl_threshold` (2.8) and NDT
stopped before `max_iterations`.

| Level | When |
|---|---|
| OK | The last scan was good |
| WARN | 1 or 2 bad scans in a row |
| ERROR | 3 or more bad scans in a row, or no good scan yet. Don't use the pose. |

Its key/values are the last scan's `nvtl`, `iterations` and `converged` (`true` if the scan
was good by the rule above).

**Why 2.8.** Tested on Town07 laps of about 27 minutes:

| Map and bag | False ERRORs with 2.8 |
|---|---|
| Same CARLA version (4 laps) | 0 |
| Different versions, 0.9.16 and 1.0 (3 laps) | 17 to 30 per lap, with the pose still accurate |

- **The map must match the scene.** On a map from the other version, NVTL drops to about 2.1
  in places. Check the threshold again for a new map, simulator version or LiDAR, and set
  it with the `nvtl_threshold` launch argument.
- **Not higher:** the ticket's 1st percentile of the clean run (3.01) gives 12 false ERRORs on
  the spawn5 bag, because low scans come in clusters. Above 2.868 there is at least one.
- **OK doesn't prove the pose is right.** After a 5 to 8 m offset, NDT briefly matched the wrong
  place with NVTL up to about 3, and the status said OK. 2 m offsets never did this.

It only judges the scans NDT ran on: if NDT stops publishing, the last status repeats.
The 10 Hz follows the ROS clock, so in simulation nothing is sent while `/clock` is stopped.

## NDT bag test

Replays a filtered CARLA bag through the whole stack, records the output and scores
it against CARLA's ground truth, in one command. Run it in the dev container after
`cd /ws && colcon build`:

```bash
ros2 run ap1_localization ndt_bag_test \
  --bag carla/<name>_filtered \
  --map-run <mapping run folder>
```

- `--bag`: a filtered CARLA bag (`record_bag --wheel-speed --filter`), as a path or a
  name in `bags/`. Without `/ap1/actuation/speed` dead reckoning can't move between
  NDT matches; the script warns about it.
- `--map-run`: the `map_bag` / `map_carla` run folder whose map NDT should use, as a path
  or a name in `maps/`. **It must be the same CARLA town as the bag.** The script uses
  its `results/map/GlobalMap.pcd` and `results/ground_truth_trajectory.tum` (the
  first pose is where the map frame sits in CARLA's world). `--pointcloud-map` and
  `--mapping-ground-truth` override either one. Runs mapped before #162 (map starting
  at the LiDAR, not `base_link`) are refused: map the bag again with `map_bag`.

It waits 25 s for the map to load (`--play-delay`; the 229 MB Town07 map takes about 19 s, and scans that arrive earlier get dropped), plays the bag at 1x (`--rate`,
keep 1.0 when checking the rate), stops a few seconds after the bag ends, then
prints the summary. It plays only the topics localization uses: the bag's
`/ground_truth/tf` (`carla_map → base_link`) is left out, because Foxglove reads
every TF topic and would see `base_link` with two parents.

To watch a run in Foxglove, add `--foxglove`: it starts the Foxglove bridge with the
run, so connect to `ws://127.0.0.1:8765` during the 25 s wait. Use fixed frame `map`
and follow `base_link`. Reconnect for each run so Foxglove drops the previous run's
transforms. The results bag can also be opened in Foxglove afterwards (no scans or map). Everything goes to `bags/ndt_tests/<date>_<time>_<bag>/`:

| File | What |
|---|---|
| `summary.txt` / `summary.json` | The numbers and the two checks |
| `overlay.png` | NDT's path over the true path, and horizontal error over time |
| `estimate_world.tum`, `ground_truth.tum` | Both trajectories in CARLA's world frame (for evo or ML-24) |
| `run_bag/` | Results bag: pose, health, ground truth, NDT pose/guess/debug topics, TF |
| `run.log`, `inputs.json` | Launch output, and what the run used |

To rescore a run (after changing the scoring) without replaying:
`ros2 run ap1_localization ndt_bag_test --score-only bags/ndt_tests/<run>`.

### What the summary means

- **NF-003**: horizontal error 95th percentile ≤ 0.5 m, judged **after the best fit**
  (see below).
- **NF-07**: pose rate ≥ 10 Hz. Until the EKF lands the pose is NDT's own, so it can't
  beat the LiDAR's 10 Hz. The check passes at ≥ 9.5 Hz (NDT kept up with the scans);
  "gaps > 0.15 s" counts scans it missed. If it fails, NDT is too slow: downsample
  each scan before NDT (voxel grid) and note the leaf size.
- **Mean offset** is the average estimate − truth in x, y, z. A constant offset
  points at the map frame, not NDT: for example, about +2.5 m in z would mean the
  LIO-SAM map starts at the LiDAR rather than at `base_link`.
- **In CARLA world** is the error with the pose moved into CARLA's world frame using
  the same mapping origin the relay seeds from, with no alignment. It's shown, not
  judged: it includes where the map sits in CARLA's world.
- **After best fit** is the error left once the estimate is rotated and shifted to
  best match the truth (like `evo_ape --align` and ML-24's `evaluate_run`), plus that
  rotation and shift. **NF-003 is judged on this.** Since #162 the map starts at
  `base_link` at t=0, but LIO-SAM gains about 0.7° of heading in its first metres and
  we keep it (a real kart has no ground truth to fix it, and there the map is the
  world). That turn alone puts a few metres between the map and CARLA far from the
  start, with NDT doing nothing wrong. If the fit's yaw or tilt is much bigger than
  ~1°, or its shift is metres, check the map. If the error after the fit is still
  big, the map itself is bent (LIO-SAM drift) or NDT is off.
- If evo is installed, the summary also has `evo_ape` with and without `--align` as a
  cross-check (its numbers are 3D).

The scoring lives in `scripts/ndt_bag_test.py` (`score()`) until ML-24's trajectory
eval can score a pose topic. Its maths is tested without ROS:

```bash
cd src/localization && python3 -m pytest test/test_ndt_bag_test.py
```

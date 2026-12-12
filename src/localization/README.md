# ap1_localization

Turns LiDAR, IMU and wheel speed into the car's pose on the prior map:
`/ap1/localization/pose` (`geometry_msgs/PoseWithCovarianceStamped`, frame `map`,
ICD #11) and the `map → odom → base_link` TF tree (ICD #12). Design: Localization (5.4).

## Nodes

| Node | What it does |
|---|---|
| `dead_reckoning_node` | `odom → base_link` from IMU yaw rate + `/ap1/actuation/speed` |
| `ndt_tf_relay` | Feeds Autoware NDT one scan at a time with a TF-based guess, turns each match into `map → odom`. Seeds the first pose from CARLA ground truth (sim only for now). |
| `localization_node` | Republishes NDT's pose on `/ap1/localization/pose` |
| Autoware `ndt_scan_matcher`, `pointcloud_map_loader` | Scan matching and the map (apt packages, not built here) |

## Launch files

| File | Starts |
|---|---|
| `localization.launch.py` | Everything above, plus static sensor TFs when `mounts_file` is set |
| `ndt_sim.launch.py` | Map loader, NDT and the relay (included by the main launch) |
| `map_loader.launch.py` | Just the map |
| `ndt_bag_test.launch.py` | The main launch + bag playback + recording, for the bag test below |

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
  `--mapping-ground-truth` override either one.

It waits 25 s for the map to load (`--play-delay`; the 229 MB Town07 map takes about 19 s, and scans that arrive earlier get dropped), plays the bag at 1x (`--rate`,
keep 1.0 when checking the rate), stops a few seconds after the bag ends, then
prints the summary. It plays only the topics localization uses: the bag's
`/ground_truth/tf` (`carla_map → base_link`) is left out, because Foxglove reads
every TF topic and would see `base_link` with two parents.

To watch a run in Foxglove, use fixed frame `map` and follow `base_link`. After
restarting a bag, reconnect Foxglove so it drops the previous run's transforms. Everything goes to `bags/ndt_tests/<date>_<time>_<bag>/`:

| File | What |
|---|---|
| `summary.txt` / `summary.json` | The numbers and the two checks |
| `overlay.png` | NDT's path over the true path, and horizontal error over time |
| `estimate_world.tum`, `ground_truth.tum` | Both trajectories in CARLA's world frame (for evo or ML-24) |
| `run_bag/` | Results bag: pose, ground truth, NDT pose/guess/debug topics, TF |
| `run.log`, `inputs.json` | Launch output, and what the run used |

To rescore a run (after changing the scoring) without replaying:
`ros2 run ap1_localization ndt_bag_test --score-only bags/ndt_tests/<run>`.

### What the summary means

- **NF-003**: horizontal error 95th percentile ≤ 0.5 m.
- **NF-07**: pose rate ≥ 10 Hz. Until the EKF lands the pose is NDT's own, so it can't
  beat the LiDAR's 10 Hz. The check passes at ≥ 9.5 Hz (NDT kept up with the scans);
  "gaps > 0.15 s" counts scans it missed. If it fails, NDT is too slow: downsample
  each scan before NDT (voxel grid) and note the leaf size.
- **Mean offset** is the average estimate − truth in x, y, z. A constant offset
  points at the map frame, not NDT: for example, about +2.5 m in z would mean the
  LIO-SAM map starts at the LiDAR rather than at `base_link`.
- Errors are measured in CARLA's world frame using the same mapping origin the relay
  seeds from, with **no alignment**, so constant offsets count as error. If evo is
  installed, the summary also has `evo_ape` with and without `--align` as a cross-check.
- **After best fit** is the error left once the estimate is rotated and shifted to
  best match the truth, plus that rotation and shift. It's a diagnostic, not NF-003.
  If it's small while the main error is big, NDT is matching the map fine and the map
  sits slightly wrong in CARLA's world: the fit's yaw, tilt and shift say by how much.
  If it's still big, the map itself is bent (LIO-SAM drift).

The scoring lives in `scripts/ndt_bag_test.py` (`score()`) until ML-24's trajectory
eval can score a pose topic. Its maths is tested without ROS:

```bash
cd src/localization && python3 -m pytest test/test_ndt_bag_test.py
```

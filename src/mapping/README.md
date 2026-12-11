# Mapping (5.3): CARLA map in one command

`ros2 run ap1_mapping map_carla` runs the whole mapping pipeline:

```
CARLA drive ─record_bag─> raw bag ─filter_bag─> filtered bag ─run_lio_sam─> map + trajectories + summary
```

The filtered bag carries the same ICD topics the kart will publish
(`/sensing/lidar/pointcloud`, `/sensing/imu/data`, `/tf_static`), so everything
after the filter is the same pipeline we'll run on real kart bags.

## What's in this package

`ap1_mapping` is a Python (`ament_python`) ROS package of offline tools: bag in,
map out (only localization runs on the kart). `colcon build` installs the code,
one `ros2 run ap1_mapping <tool>` command per tool, and the LIO-SAM launch file
and params (`ros2 launch ap1_mapping lio_sam_carla.launch.py`), all usable from
any folder once the workspace is sourced.

| Command | Does |
|---|---|
| `ros2 run ap1_mapping map_carla` | record + filter a CARLA drive, then map it (one command) |
| `ros2 run ap1_mapping map_bag` | map any recorded bag, CARLA or kart |
| `ros2 run ap1_mapping record_bag` / `filter_bag` | the two CARLA steps on their own |
| `ros2 run ap1_mapping run_lio_sam` | LIO-SAM on one bag (what `map_bag` uses) |
| `ros2 run ap1_mapping summarize_run` | the summary for an existing run's `results/` |

| Folder | What |
|---|---|
| [setup.py](setup.py), [package.xml](package.xml) | build: installs `ap1_mapping/`, the commands above, `launch/` and `config/` |
| [config/](config/) | LIO-SAM params (`lio_sam_carla.yaml`, `lio_sam_paper.yaml`), kart sensor mounts (`mounts_kart.yaml`, placeholder) |
| [launch/](launch/) | `lio_sam_carla.launch.py` (LIO-SAM + optional sensor mounts from a YAML file) |
| [ap1_mapping/simulation/](ap1_mapping/simulation/README.md) | CARLA: record a drive, filter it to the kart's sensors |
| [ap1_mapping/map_generation/](ap1_mapping/map_generation/README.md) | bag → map: `map_bag` (any bag), `map_carla` (CARLA in one command), `run_lio_sam`, `summarize_run` |
| [test/](test/README.md) | `cd src/mapping && python3 -m pytest test` |

## Before the first run (once per machine)

1. Open a dev container ([docker/README.md](../../docker/README.md)):
   `all-dev-cpu` (or the IDE's devcontainer) for mapping bags, with LIO-SAM
   prebuilt in `/opt/ap1`; `mapping-carla-dev` for CARLA recording, which has
   the CARLA client installed (x86_64 only, runs under Rosetta on a Mac). Bags and
   maps go in the repo's `bags/` and `maps/`, mounted at `/ws/bags` and `/ws/maps`.
2. Build from `/ws`: `colcon build`. The dev containers install with symlinks,
   so edits to existing Python files count immediately; new files or commands
   need a rebuild.
3. For checking the map: `pip install evo --break-system-packages` (error vs
   ground truth), `sudo apt install pcl-tools` (`pcl_viewer`), and optionally
   [CloudCompare](https://www.cloudcompare.org/) on Windows.
4. CARLA on Windows, scripts in WSL: turn on mirrored networking. See
   [ap1_mapping/simulation/recorder/README.md](ap1_mapping/simulation/recorder/README.md), "Recording a raw bag".

## Start CARLA

One CARLA instance (1.0) is enough; the script loads the map you ask for
inside it (the window freezes for up to a minute while it loads).

```
CarlaUE4.exe                     # with a window: the view follows the car from above
CarlaUE4.exe -RenderOffScreen    # no window: lighter, once a town is known to work
```

Keep the window for the first run on a new town so you can see the car get
stuck or drive somewhere unexpected. Ports 2000 and 2001 must be reachable.

## Run it

From any folder, with ROS and the workspace sourced (the tools check, they don't source them for you):

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run ap1_mapping map_carla --map Town01 --short
```

The script checks your setup, records a closed loop, filters it to the kart's
sensors, runs LIO-SAM at 0.5×, saves the map and prints a summary. Drop
`--short` to drive every road of the map (much longer, much bigger bags).

The raw and filtered bags go to the repo's `bags/carla/` (`/ws/bags/carla` in
the containers); the map goes to `maps/<date>_<time>_<town>/` (`/ws/maps/...`).

To map a bag you already recorded, from CARLA or the kart (CARLA not needed):

```bash
ros2 run ap1_mapping map_bag --bag carla/<name>_filtered
ros2 run ap1_mapping map_bag --bag kart/<name> --mounts $(ros2 pkg prefix ap1_mapping)/share/ap1_mapping/config/mounts_kart.yaml
```

`--bag` is a path or a name inside the repo's `bags/` (`/ws/bags`). What a kart bag must contain,
and why the mounts come from a YAML file instead of the bag: see
[ap1_mapping/map_generation/README.md](ap1_mapping/map_generation/README.md).
`--dry-run` prints the commands without running them.

**Towns:** Town01 works. **Town02 crashes CARLA 0.9.16** at the same spot every
time (by the plaza, about 47% of the `--short` loop) with "Fatal error" or "Pure
virtual function being called". It's a CARLA bug, not your machine: use
Town01, Town03 or Town05. Open highway towns (Town04/06) give the LiDAR little
to match.

## What you get

Each run gets its own folder in the repo's `maps/`, `<date>_<time>_<map>/`.
The `.pcd` maps and LIO-SAM `.tum` trajectories are in base_link's frame at
t=0, tilt and heading included (`map_bag` moves them there from LIO-SAM's frame,
which starts at the lidar, levelled by the IMU), and the trajectories are
base_link poses.

| File | What it is |
|---|---|
| `results/map/GlobalMap.pcd` | the map (0.2 m voxels) |
| `results/map/CornerMap.pcd`, `SurfMap.pcd` | LIO-SAM's edge and surface feature maps |
| `results/map/trajectory.pcd` | keyframe positions; `intensity` is the keyframe number (0 = start) |
| `results/lio_sam_optimized_trajectory.tum` | LIO-SAM's path after loop closure |
| `results/lio_sam_trajectory.tum` | LIO-SAM's live odometry, before loop closure |
| `results/ground_truth_trajectory.tum` | CARLA's true path |
| `results/ape.txt` | error vs ground truth (only if `evo` is installed) |
| `results/lio_sam.log` | LIO-SAM's output |
| `lio_sam_params.yaml` | the exact params this map was made with |
| `bag_raw/`, `bag_filtered/` | the recorded bags (only with `--map`) |
| `run.log` | everything the script printed |

The `.tum` files are paths as text, one pose per line
(`time x y z qx qy qz qw`). They don't make the map; they're how you measure it.

## Is the map good?

**Reference run** (Town01 `--short`, 0.73 km, CV7 IMU values, 2026-11-11):

| Check | Result |
|---|---|
| LIO-SAM path vs ground truth length | 723.2 m vs 724.0 m |
| Error after loop closure (evo RMSE) | 0.33 m (max 0.58 m) |
| Error before loop closure (live odometry) | 1.68 m (max 3.46 m) |
| Height difference, first vs last keyframe | 3.4 cm |
| GlobalMap.pcd size | 39 MB |

**1. Error vs ground truth (the number that matters).** In `results/`:

```bash
evo_ape tum ground_truth_trajectory.tum lio_sam_optimized_trajectory.tum --align --t_max_diff 0.05 --save_results opt.zip
evo_ape tum ground_truth_trajectory.tum lio_sam_trajectory.tum --align --t_max_diff 0.05 --save_results live.zip
evo_res live.zip opt.zip
```

`rmse` is the headline. The optimized path should be clearly lower than the
live one; if not, loop closure didn't help. To see it, add
`-p --plot_mode xy` (path colored by error), or overlay all three paths:

```bash
evo_traj tum lio_sam_trajectory.tum lio_sam_optimized_trajectory.tum \
  --ref ground_truth_trajectory.tum --align -p --plot_mode xy
```

No plot window in WSL? `evo_config set plot_backend Agg`, add
`--save_plot plot.png`, then `explorer.exe .` to open it from Windows.

**The summary's "end-to-end error" is only a rough check.** The car stops up to
a metre from where it started, and LIO-SAM adds a keyframe only every 1 m, so
about 1 m there is normal. Trust evo.

**2. Look at the map.**

- Quick look: `pcl_viewer results/map/GlobalMap.pcd` (`1`–`5` colors, `+`/`-` point size, `r` reset).
- Closer check in CloudCompare: open `GlobalMap.pcd` from the repo's `maps/`
  folder on your computer (the container writes it there).
  1. Find the start: also open `map/trajectory.pcd`, set Colors → Scalar field →
     `intensity`, point size 5. Blue is the start (at 0, 0, 0), red is the end.
  2. Look for doubled walls: Tools → Segmentation → Cross Section. Set a thin box
     (e.g. X 30, Y 2, full Z) across the start/end area and view it from the side.
     A good map has one ground line and single outlines; the same shape twice,
     offset, means the loop didn't fully close there.
  3. Measure anything with Tools → Point picking.

## Running LIO-SAM by hand

For tuning or debugging, run the pieces yourself and watch in RViz:

```bash
ros2 launch ap1_mapping lio_sam_carla.launch.py          # LIO-SAM + RViz; params_file:=<yaml> rviz:=false
ros2 bag play <run>/bag_filtered --clock --rate 0.5       # second terminal; space bar pauses
ros2 service call /lio_sam/save_map lio_sam/srv/SaveMap "{resolution: 0.2, destination: '/../../ws/maps/manual_map'}"
```
LIO-SAM saves to `$HOME` + `destination`, so this lands in `/ws/maps/manual_map`
(the repo's `maps/`).

`destination` is relative to your home folder, and LIO-SAM deletes that folder
before writing, so use a new one each time.

## Options

`map_carla` options (`map_bag` shares `--params`, `--mounts`, `--rate`, `--paper-imu`, `--out`, `--dry-run`):

| Option | Default | Use it when |
|---|---|---|
| `--map <Town>` | | recording a new drive |
| `--short` | off | you want the quick loop, not every road |
| `--spawn-point N` | 0 | the route fails ("can't get back to the start", "inside a junction"); check the printed route changes |
| `--paper-imu` | off | LIO-SAM's IMU node dies or the path flies off (uses the paper's IMU noise instead of the CV7 values) |
| `--rate R` | 0.5 | slower if LIO-SAM falls behind |
| `--host <host>` | `$CARLA_HOST` or `localhost` | CARLA runs on another machine (e.g. a desktop when a laptop struggles) |
| `--params <yaml>` | the installed `config/lio_sam_carla.yaml` | trying other LIO-SAM params |
| `--mounts <yaml>` | the CARLA car's mounts (`ap1_mapping/simulation/config/mounts.yaml`, installed with the code: after editing it, rebuild unless you use `--symlink-install`) | other sensor mounts (used both to place the CARLA sensors and on `/tf_static` while mapping) |
| `--name <text>` | the town, e.g. `town01_short` | naming a run: bags `<date>_<time>_<text>_raw/_filtered`, map folder `<date>_<time>_<text>` |
| `--bag-dir <dir>` | `/ws/bags/carla` (`$AP1_BAGS/carla`) | keeping the bags somewhere else |
| `--out <dir>` | `/ws/maps` (`$AP1_MAPS`) | saving runs somewhere else |

## When it goes wrong

| Symptom | Fix |
|---|---|
| `lio_sam isn't built` / `ap1_mapping isn't built` | Do "Before the first run" above |
| `Package 'ap1_mapping' not found` / `No executable found` | Build it (`colcon build --packages-select ap1_mapping`) and `source install/setup.bash`; a new command needs a rebuild even with `--symlink-install` |
| `ROS 2 isn't sourced` / `can't import rclpy` | `source /opt/ros/jazzy/setup.bash && source install/setup.bash`; deactivate any venv (e.g. perception's) |
| Route fails before driving | Try another `--spawn-point`; check the printed route length changes (nearby spawn points can give the same loop) |
| CARLA "Fatal error" / "Pure virtual function being called" mid-drive | Town02 bug (see Towns). Use another town. Crash dumps: `%LOCALAPPDATA%\CarlaUE4\Saved\Crashes` |
| `time-out ... waiting for the simulator` | CARLA crashed or froze. Restart CARLA (it may be stuck in synchronous mode) |
| Recording stopped early ("is partial") | The bag is still usable for testing (no loop closure): `ros2 run ap1_mapping filter_bag <raw> <filtered>`, then `ros2 run ap1_mapping map_bag --bag <filtered>` |
| `LIO-SAM run FAILED`, `imuPreintegration` died, or `Large velocity` in the log | Rerun the same bag: `ros2 run ap1_mapping map_bag --paper-imu --bag carla/<name>_filtered` |
| `mapOptimization ... escalating to 'SIGTERM'` in `lio_sam.log` | Harmless: LIO-SAM's own save on shutdown (`savePCD: true`) was slow. The map was already saved |
| Two paths in RViz, or an old run interfering | `pkill -f lio_sam_`, then check `ros2 node list` is empty |
| Large evo error or a doubled map | Loop closure missed. Use a town with buildings |
| Low disk warning | Raw bags are big; free space or use `--short` |

Don't keep anything in `~/ap1_maps/lio_sam_carla/`: LIO-SAM deletes it on every
shutdown. The map that matters is in the run folder.
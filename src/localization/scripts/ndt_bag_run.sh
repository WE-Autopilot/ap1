#!/usr/bin/env bash
# Replay a CARLA bag through NDT and write per-scan convergence stats.
#
#   ros2 run ap1_localization ndt_bag_run.sh \
#     --bag bags/carla/<run>_filtered \
#     --mapping-results maps/<mapping run>/results \
#     --out ndt_runs/<name> [--offset-x 2.0] [--offset-y 0.0] [--duration 40] \
#     [--rate 1.0] [--ndt-params my_ndt.param.yaml]
#
# Needs: ROS 2 + this workspace sourced. The bag must have /ap1/actuation/speed (wheel
# speed, for dead reckoning) and /ground_truth/odometry. --mapping-results is a map_bag
# results folder (map/GlobalMap.pcd + ground_truth_trajectory.tum) of the same town.
#
# Writes to --out: ndt_stats.csv (one row per scan, see ndt_stats.py), summary.txt,
# rec/ (the recording) and a log per process.
#
# Offset test: --offset-x/--offset-y start map -> odom that far (m) from ground truth.
#
# Why it is written this way (each one cost real debugging time):
# - Dead reckoning starts AFTER NDT is up. Started first, ndt_tf_relay often never
#   received odom TF and silently never seeded map -> odom.
# - ndt_tf_relay asks NDT to activate once; the reply is sometimes lost, and then NDT
#   never runs. The script waits for "activated" and restarts everything if it doesn't come.
# - Every process runs in its own process group and the whole group is killed:
#   killing the `ros2 run`/`ros2 launch` wrapper alone leaves the nodes running, and
#   leftover nodes from an earlier run corrupt the next one. SIGTERM, not SIGINT:
#   background jobs in a script ignore SIGINT.
# - `fastdds shm clean` afterwards: force-killed nodes leave shared-memory files in
#   /dev/shm that make later runs lose messages.
# - Runs on ROS_DOMAIN_ID 42 (unless set) with localhost discovery, so a replay never
#   mixes with a live CARLA bridge or another machine.
set -u

usage() { sed -n '2,13p' "$0"; exit "${1:-0}"; }
bag=; results=; out=; ox=0.0; oy=0.0; rate=1.0; duration=; params=
while [ $# -gt 0 ]; do
  case $1 in
    --bag) bag=$2; shift 2 ;;
    --mapping-results) results=$2; shift 2 ;;
    --out) out=$2; shift 2 ;;
    --offset-x) ox=$2; shift 2 ;;
    --offset-y) oy=$2; shift 2 ;;
    --rate) rate=$2; shift 2 ;;
    --duration) duration=$2; shift 2 ;;
    --ndt-params) params=$2; shift 2 ;;
    -h|--help) usage ;;
    *) echo "unknown argument: $1" >&2; usage 1 ;;
  esac
done
[ -n "$bag" ] && [ -n "$results" ] && [ -n "$out" ] || usage 1
for f in "$bag/metadata.yaml" "$results/map/GlobalMap.pcd" "$results/ground_truth_trajectory.tum"; do
  [ -e "$f" ] || { echo "missing: $f" >&2; exit 1; }
done
command -v ros2 >/dev/null && ros2 pkg prefix ap1_localization >/dev/null 2>&1 ||
  { echo "source ROS 2 and this workspace first" >&2; exit 1; }
if [ -z "${NDT_BAG_RUN_TRY:-}" ] && [ -e "$out" ]; then
  echo "$out already exists; pick a new --out" >&2; exit 1
fi
rm -rf "$out"; mkdir -p "$out"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}

pids=()
cleanup() {
  for p in "${pids[@]}"; do kill -TERM -- -"$p" 2>/dev/null; done
  sleep 3
  for p in "${pids[@]}"; do kill -9 -- -"$p" 2>/dev/null; done
  fastdds shm clean >/dev/null 2>&1
}
trap cleanup EXIT

setsid ros2 launch ap1_localization ndt_sim.launch.py \
  mapping_ground_truth:="$results/ground_truth_trajectory.tum" \
  pointcloud_map:="$results/map/GlobalMap.pcd" \
  initial_offset_x:="$ox" initial_offset_y:="$oy" ${params:+ndt_params:="$params"} \
  > "$out/ndt.log" 2>&1 & pids+=($!)

activated=0
for _ in $(seq 60); do
  grep -q 'NDT scan matcher activated' "$out/ndt.log" && { activated=1; break; }
  sleep 1
done
if [ $activated = 0 ]; then
  try=${NDT_BAG_RUN_TRY:-1}
  echo "NDT did not activate (attempt $try of 4)" >&2
  cleanup; trap - EXIT
  [ "$try" -lt 4 ] || exit 1
  NDT_BAG_RUN_TRY=$((try + 1)) exec "$0" --bag "$bag" --mapping-results "$results" --out "$out" \
    --offset-x "$ox" --offset-y "$oy" --rate "$rate" ${duration:+--duration "$duration"} \
    ${params:+--ndt-params "$params"}
fi

sleep 2
setsid ros2 run ap1_localization dead_reckoning_node --ros-args -p use_sim_time:=true \
  > "$out/dead_reckoning.log" 2>&1 & pids+=($!)
sleep 3
setsid ros2 bag record -o "$out/rec" --use-sim-time \
  /localization/ndt/pose /localization/ndt/iteration_num /localization/ndt/transform_probability \
  /localization/ndt/nearest_voxel_transformation_likelihood /ground_truth/odometry \
  /ap1/localization/health \
  > "$out/record.log" 2>&1 & rec=$!; pids+=($rec)
sleep 3
echo "Playing $bag${duration:+ for $duration s} (logs in $out)"
ros2 bag play "$bag" --clock --rate "$rate" ${duration:+--playback-duration "$duration"} \
  > "$out/play.log" 2>&1
sleep 5
kill -TERM -- -"$rec"; wait "$rec"
cleanup; trap - EXIT

ros2 run ap1_localization ndt_stats.py "$out/rec" \
  --mapping-ground-truth "$results/ground_truth_trajectory.tum" --out "$out/ndt_stats.csv" \
  | tee "$out/summary.txt"

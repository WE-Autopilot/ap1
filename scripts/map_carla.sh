#!/usr/bin/env bash
# One command for a CARLA mapping run: record a drive, filter it to the kart's
# sensors, run it through LIO-SAM, save the map and trajectories, print a summary.
#
#   scripts/map_carla.sh --map Town01 --short          # record a new loop and map it
#   scripts/map_carla.sh --bag ~/WEAP/bags/<x>_filtered # map a bag you already have
#
# See src/mapping/README.md. Run scripts/map_carla.sh --help for every option.
#
set -euo pipefail   # stop on any error, any unset variable, any failure inside a pipe

AP1="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"   # repo root, wherever you run from
# shellcheck source=lib/preflight.sh
source "$AP1/scripts/lib/preflight.sh"   # die, source_ros, require_*, stop_leftovers, ...
PARAMS="$AP1/src/mapping/config/lio_sam_carla.yaml"
# LIO-SAM's 4 node processes, as a pgrep pattern (to clean up before and after a run).
LIO_SAM_PROCS='lio_sam_(imuPreintegration|imageProjection|featureExtraction|mapOptimization)'

# Defaults; the flags below override them.
MAP=""; SHORT=""; SPAWN=""; BAG=""; RATE="0.5"; HOST="${CARLA_HOST:-localhost}"
OUT_ROOT="$HOME/WEAP/maps"; PAPER_IMU=0; DRY_RUN=0; MIN_DISK_GB=20

usage() {
    cat <<EOF
Usage:
  scripts/map_carla.sh --map <Town> [--short] [--spawn-point N] [options]
  scripts/map_carla.sh --bag <filtered_bag> [options]

Record + map (CARLA must be running):
  --map <Town>        CARLA map to drive, e.g. Town01
  --short             smallest closed loop through the spawn point (much faster)
  --spawn-point N     where the loop starts and ends (try another if the route fails)
  --host <host>       CARLA host (default: \$CARLA_HOST or localhost)

Map an existing bag (no CARLA needed):
  --bag <path>        a *_filtered bag from simulation/filter_bag.py

Options:
  --rate R            LIO-SAM playback rate (default: 0.5)
  --paper-imu         use the LIO-SAM paper IMU noise values instead of the CV7 ones
  --params <yaml>     LIO-SAM params file (default: src/mapping/config/lio_sam_carla.yaml)
  --out <dir>         parent folder for runs (default: ~/WEAP/maps)
  --dry-run           print what would run and stop
  -h, --help          this help
EOF
}

# ---------- flags ----------
# ${2:?msg} means "the flag's value, or exit with msg if there isn't one".
while [[ $# -gt 0 ]]; do
    case "$1" in
        --map) MAP="${2:?--map needs a value}"; shift 2 ;;
        --short) SHORT="--short"; shift ;;
        --spawn-point) SPAWN="${2:?--spawn-point needs a value}"; shift 2 ;;
        --host) HOST="${2:?--host needs a value}"; shift 2 ;;
        --bag) BAG="${2:?--bag needs a value}"; shift 2 ;;
        --rate) RATE="${2:?--rate needs a value}"; shift 2 ;;
        --paper-imu) PAPER_IMU=1; shift ;;
        --params) PARAMS="${2:?--params needs a value}"; shift 2 ;;
        --out) OUT_ROOT="${2:?--out needs a value}"; shift 2 ;;
        --dry-run) DRY_RUN=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; die "unknown option: $1" ;;
    esac
done

# Reject flag combinations that make no sense.
[[ -n "$MAP" && -n "$BAG" ]] && die "give --map (record a new drive) or --bag (use an existing one), not both"
[[ -z "$MAP" && -z "$BAG" ]] && { usage >&2; die "give --map or --bag"; }
[[ -n "$BAG" && ( -n "$SHORT" || -n "$SPAWN" ) ]] && die "--short and --spawn-point only apply with --map"
[[ -f "$PARAMS" ]] || die "params file not found: $PARAMS"

# ---------- run folder + commands ----------
# One folder per run: <date>_<time>_<map or bag name>
if [[ -n "$MAP" ]]; then
    NAME="$(echo "$MAP" | tr '[:upper:]' '[:lower:]')${SHORT:+_short}"   # e.g. town01_short
else
    BAG="$(cd "$(dirname "$BAG")" && pwd)/$(basename "$BAG")"   # make the path absolute
    [[ -d "$BAG" ]] || die "bag folder not found: $BAG"
    NAME="$(basename "$BAG")"
fi
RUN_DIR="$OUT_ROOT/$(date +%Y-%m-%d_%H%M)_$NAME"
RESULTS="$RUN_DIR/results"
[[ -e "$RUN_DIR" ]] && die "$RUN_DIR already exists; wait a minute or use --out"

# Each stage's command is built as an array (paths with spaces stay intact),
# so --dry-run can print exactly what would run.
if [[ -n "$MAP" ]]; then
    RAW="$RUN_DIR/bag_raw"
    BAG="$RUN_DIR/bag_filtered"   # record_bag.py --filter writes <raw minus _raw>_filtered
    RECORD=(python3 "$AP1/simulation/record_bag.py" --map "$MAP" --host "$HOST" --out "$RAW" --filter)
    [[ -n "$SHORT" ]] && RECORD+=(--short)
    [[ -n "$SPAWN" ]] && RECORD+=(--spawn-point "$SPAWN")
fi

LIO=(python3 "$AP1/scripts/run_lio_sam.py" --bag "$BAG" --params "$RUN_DIR/lio_sam_params.yaml"
     --launch-pkg ap1_mapping --launch-file lio_sam_carla.launch.py
     --rate "$RATE" --output "$RESULTS" --ground-truth)

if [[ $DRY_RUN -eq 1 ]]; then
    echo "Run folder: $RUN_DIR"
    [[ -n "$MAP" ]] && echo "1. ${RECORD[*]}"
    echo "2. ${LIO[*]}"
    echo "   params: $PARAMS$([[ $PAPER_IMU -eq 1 ]] && echo ' (paper IMU noise)')"
    exit 0
fi

# ---------- checks, before anything slow ----------
# Each check exits with a message saying how to fix it (see lib/preflight.sh),
# so a run never dies 20 minutes in on something we could have caught here.
source_ros "$AP1"
require_pkg lio_sam "lio_sam isn't built (see SETUP.md, LIO-SAM)"
require_pkg ap1_mapping "ap1_mapping isn't built: colcon build --packages-select ap1_mapping"
if [[ -n "$MAP" ]]; then
    require_python_module carla \
        "CARLA client missing: python3 -m pip install -r simulation/requirements.txt --break-system-packages"
fi
mkdir -p "$RUN_DIR"
if [[ -n "$MAP" ]]; then warn_low_disk "$RUN_DIR" "$MIN_DISK_GB"; fi
stop_leftovers "$LIO_SAM_PROCS|ros2 bag play" "LIO-SAM / bag playback"

# ---------- params ----------
# Params copy kept with the results, so every map records what made it.
# --paper-imu swaps the 4 IMU noise values in that copy for the LIO-SAM paper's;
# the original file is never touched.
cp "$PARAMS" "$RUN_DIR/lio_sam_params.yaml"
if [[ $PAPER_IMU -eq 1 ]]; then
    sed -i -E \
        -e 's/^([[:space:]]*imuAccNoise:).*/\1 3.99e-3   # paper value (--paper-imu)/' \
        -e 's/^([[:space:]]*imuGyrNoise:).*/\1 1.56e-3   # paper value (--paper-imu)/' \
        -e 's/^([[:space:]]*imuAccBiasN:).*/\1 6.44e-5   # paper value (--paper-imu)/' \
        -e 's/^([[:space:]]*imuGyrBiasN:).*/\1 3.56e-5   # paper value (--paper-imu)/' \
        "$RUN_DIR/lio_sam_params.yaml"
fi

# From here on, everything printed also goes into run.log.
LOG="$RUN_DIR/run.log"
echo "Run folder: $RUN_DIR (log: $LOG)"
exec > >(tee -a "$LOG") 2>&1

# ---------- 1. record + filter ----------
if [[ -n "$MAP" ]]; then
    echo; echo "== 1/2 Recording $MAP in CARLA ($HOST), then filtering =="
    "${RECORD[@]}"
    [[ -d "$BAG" ]] || die "filtered bag not found at $BAG"
fi

# ---------- 2. LIO-SAM ----------
echo; echo "== 2/2 LIO-SAM at ${RATE}x on $(basename "$BAG") =="
# `&& LIO_OK=1` keeps a failure from stopping the script (set -e), so we still
# wait for the shutdown save and print the hint below.
LIO_OK=0
"${LIO[@]}" && LIO_OK=1

# run_lio_sam.py doesn't wait for the launch to exit; let LIO-SAM finish its shutdown save.
wait_for_exit 'lio_sam_mapOptimization' 30

if [[ $LIO_OK -ne 1 ]]; then
    echo
    echo "LIO-SAM run FAILED. Look in $RESULTS/lio_sam.log:"
    grep -n -i -E 'died|error|large velocity|segment|exit' "$RESULTS/lio_sam.log" 2>/dev/null | tail -15 || true
    echo "If imuPreintegration died or the path flew off, retry with --paper-imu --bag $BAG"
    exit 1
fi

# ---------- summary ----------
echo; echo "== Summary =="
python3 "$AP1/scripts/summarize_run.py" "$RESULTS"

# Optional: RMSE against ground truth, only if evo is installed.
if command -v evo_ape >/dev/null; then
    evo_ape tum "$RESULTS/ground_truth_trajectory.tum" "$RESULTS/lio_sam_optimized_trajectory.tum" \
        --align --t_max_diff 0.05 | tee "$RESULTS/ape.txt" | grep -E 'rmse|max|mean' || true
else
    echo "(pip install evo for RMSE against ground truth)"
fi

echo
echo "Map:     $RESULTS/map/GlobalMap.pcd"
echo "Results: $RESULTS"

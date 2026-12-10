#!/usr/bin/env bash
set -euo pipefail

# One-command launcher for AP1 closed-loop CARLA simulation, Foxglove, and S1-S5 scenarios.
#
# Examples:
#   scripts/run_carla_sim.sh --mode onnx --foxglove --suite S1
#   scripts/run_carla_sim.sh --mode onnx --suite all --rtf 2.0
#   scripts/run_carla_sim.sh --mode mock --foxglove --suite none   # interactive

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

MODE="onnx"
PROVIDER="cuda"
SUITE="all"
RTF="1.0"
FOXGLOVE=0
PORT="8765"
CARLA_BIN="${CARLA_BIN:-/opt/carla/CarlaUE4.sh}"
MAP_BUNDLE="$REPO_ROOT/simulation/maps/carla_town01_v0.1"
OUT_PREFIX="/tmp/carla"

usage() {
    cat <<EOF
Usage: scripts/run_carla_sim.sh [options]
  --mode <onnx|mock>       PlanT 2.0 proposer mode (default: onnx)
  --provider <cpu|cuda>    ONNX Runtime execution provider (default: cuda)
  --suite <all|S1,S3|none> Scenarios to run, or 'none' for interactive mode (default: all)
  --rtf <float>            Max real-time factor (default: 1.0)
  --foxglove               Start Foxglove WebSocket bridge & planning_viz_node
  --port <int>             Foxglove WebSocket port (default: 8765)
  --out-prefix <path>      Output prefix for .json/.md reports (default: /tmp/carla)
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --mode) MODE="$2"; shift 2 ;;
        --provider) PROVIDER="$2"; shift 2 ;;
        --suite) SUITE="$2"; shift 2 ;;
        --rtf) RTF="$2"; shift 2 ;;
        --foxglove) FOXGLOVE=1; shift ;;
        --port) PORT="$2"; shift 2 ;;
        --out-prefix) OUT_PREFIX="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 1 ;;
    esac
done

PIDS=()
STARTED_CARLA=0
cleanup() {
    echo
    echo "Shutting down CARLA simulation stack..."
    pkill -INT -f "carla_bridge_node" 2>/dev/null || true
    sleep 1
    for pid in "${PIDS[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
    if [[ $FOXGLOVE -eq 1 ]]; then
        docker rm -f ap1-foxglove-bridge >/dev/null 2>&1 || true
    fi
    if [[ $STARTED_CARLA -eq 1 ]]; then
        pkill -f CarlaUE4-Linux-Shipping 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

# 0. Verify Town01 map.osm is present (not tracked in git)
if [[ ! -f "$MAP_BUNDLE/map.osm" ]]; then
    echo "ERROR: Missing $MAP_BUNDLE/map.osm." >&2
    echo "Generate it against a running CARLA server with:" >&2
    echo "  python3 simulation/tools/build_carla_map_bundle.py" >&2
    echo "Or, if you don't have CARLA access, download map.osm from Notion and place it in $MAP_BUNDLE/." >&2
    exit 1
fi

# 1. Fetch pinned ONNX model if needed
MODEL_PATH="$REPO_ROOT/src/planning/models/plant2.onnx"
if [[ "$MODE" == "onnx" ]]; then
    "$SCRIPT_DIR/fetch_plant2_model.sh" "$REPO_ROOT/src/planning/models"
fi

# 2. Start CARLA if port 2000 is not already listening
if ! ss -tln 2>/dev/null | grep -q ':2000 '; then
    echo "Starting CARLA offscreen..."
    "$CARLA_BIN" -RenderOffScreen -nosound -quality-level=Low >/tmp/ap1_carla_server.log 2>&1 &
    PIDS+=("$!")
    STARTED_CARLA=1
    python3 -c "
import time, carla
for _ in range(45):
    try:
        c = carla.Client('localhost', 2000); c.set_timeout(2.0)
        print('CARLA ready:', c.get_server_version(), flush=True); break
    except Exception:
        time.sleep(1.0)
else:
    raise SystemExit('CARLA did not start within 45s')
"
fi

# 3. Optional Foxglove bridge
ENABLE_VIZ="false"
if [[ $FOXGLOVE -eq 1 ]]; then
    ENABLE_VIZ="true"
    "$SCRIPT_DIR/start_foxglove.sh" --port "$PORT" &
    PIDS+=("$!")
    for _ in $(seq 1 45); do
        ss -tln 2>/dev/null | grep -q ":${PORT} " && break
        sleep 1
    done
fi

set +u
source /opt/ros/jazzy/setup.bash
source "$REPO_ROOT/install/setup.bash"
set -u

# 4. Launch PnC stack
RELAY_TOPIC=""
if [[ "$SUITE" != "none" ]]; then
    RELAY_TOPIC="/ap1/planning/candidate_path_raw"
fi

ros2 launch ap1_bringup carla_sim.launch.py \
    map_bundle_dir:="$MAP_BUNDLE" \
    proposer_mode:="$MODE" \
    model_path:="$MODEL_PATH" \
    execution_provider:="$PROVIDER" \
    candidate_path_pub_topic:="$RELAY_TOPIC" \
    enable_viz:="$ENABLE_VIZ" \
    >/tmp/ap1_pnc_stack.log 2>&1 &
PIDS+=("$!")
sleep 3

# 5. Launch synchronous CARLA bridge
python3 -m simulation.bridge.carla_bridge_node \
    --map-manifest "$MAP_BUNDLE/map_manifest.json" \
    --pacing-mode realtime --max-rtf "$RTF" \
    >/tmp/ap1_carla_bridge.log 2>&1 &
PIDS+=("$!")
sleep 4

if [[ "$SUITE" == "none" ]]; then
    echo "Interactive CARLA simulation running (Ctrl+C to stop). Logs in /tmp/ap1_*.log"
    wait
    exit 0
fi

# 6. Run scenario suite
python3 -m simulation.scenarios.runner \
    --suite "$SUITE" \
    --proposer-mode "$MODE" \
    --enable-candidate-relay \
    --out-json "${OUT_PREFIX}_${MODE}.json" \
    --out-md "${OUT_PREFIX}_${MODE}.md"

#!/usr/bin/env bash
set -euo pipefail

# Headless (or GUI) SUMO closed-loop runner for AP1 planning & control testing.
#
# Supports two ego control modes:
#   --control-source command     Full PnC stack (ap1_planning + ap1_control via ap1_bringup)
#   --control-source trajectory  Planning-only mode (ap1_planning alone, ideal for planning CI)
#
# Examples:
#   scripts/run_sumo_sim.sh --mode mock --control-source trajectory --suite sumo
#   scripts/run_sumo_sim.sh --mode onnx --control-source command --suite S1,S6,S7,S8 --gui

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

MODE="mock"
PROVIDER="cpu"
SUITE="sumo"
CONTROL_SOURCE="command"
RTF="10.0"
SEED="42"
GUI=0
REMOTE_HOST=""
REMOTE_PORT=""
MAP_BUNDLE="$REPO_ROOT/simulation/maps/sumo_planning_suite_v0.1"
OUT_PREFIX="/tmp/sumo"

usage() {
    cat <<EOF
Usage: scripts/run_sumo_sim.sh [options]
  --mode <mock|onnx>                   PlanT 2.0 proposer mode (default: mock)
  --provider <cpu|cuda>                ONNX Runtime execution provider (default: cpu)
  --suite <sumo|all|S1,S6,S7|none>     Scenarios to run, or 'none' for interactive (default: sumo)
  --control-source <command|trajectory> Ego control source (default: command)
  --map-bundle <dir>                   SUMO + Lanelet2 map bundle directory
  --rtf <float>                        Max real-time factor (default: 10.0)
  --seed <int>                         SUMO RNG seed (default: 42)
  --gui                                Open sumo-gui via traci
  --remote-host <host>                 Connect to remote TraCI sumo-gui host (e.g. host.docker.internal)
  --remote-port <port>                 Connect to remote TraCI sumo-gui port (e.g. 8813)
  --out-prefix <path>                  Output prefix for .json/.md reports (default: /tmp/sumo)
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --mode) MODE="$2"; shift 2 ;;
        --provider) PROVIDER="$2"; shift 2 ;;
        --suite) SUITE="$2"; shift 2 ;;
        --control-source) CONTROL_SOURCE="$2"; shift 2 ;;
        --map-bundle) MAP_BUNDLE="$2"; shift 2 ;;
        --rtf) RTF="$2"; shift 2 ;;
        --seed) SEED="$2"; shift 2 ;;
        --gui) GUI=1; shift ;;
        --remote-host) REMOTE_HOST="$2"; shift 2 ;;
        --remote-port) REMOTE_PORT="$2"; shift 2 ;;
        --out-prefix) OUT_PREFIX="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 1 ;;
    esac
done

PIDS=()
cleanup() {
    for pid in "${PIDS[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
}
trap cleanup EXIT INT TERM

if [[ ! -f "$MAP_BUNDLE/map.osm" || ! -f "$MAP_BUNDLE/scenario.sumocfg" ]]; then
    echo "ERROR: Missing map.osm or scenario.sumocfg in $MAP_BUNDLE." >&2
    exit 1
fi

MODEL_PATH="$REPO_ROOT/src/planning/models/plant2.onnx"
if [[ "$MODE" == "onnx" ]]; then
    "$SCRIPT_DIR/fetch_plant2_model.sh" "$REPO_ROOT/src/planning/models"
fi

set +u
source /opt/ros/jazzy/setup.bash
if [[ -f "$REPO_ROOT/install/setup.bash" ]]; then
    source "$REPO_ROOT/install/setup.bash"
fi
set -u

RELAY_TOPIC=""
if [[ "$SUITE" != "none" ]]; then
    RELAY_TOPIC="/ap1/planning/candidate_path_raw"
fi

if [[ "$CONTROL_SOURCE" == "trajectory" ]]; then
    ros2 launch ap1_planning planning.launch.py \
        map_bundle_dir:="$MAP_BUNDLE" \
        proposer_mode:="$MODE" \
        model_path:="$MODEL_PATH" \
        execution_provider:="$PROVIDER" \
        vehicle_profile:=carla \
        use_sim_time:=true \
        candidate_path_pub_topic:="$RELAY_TOPIC" \
        enable_viz:=false \
        >/tmp/ap1_sumo_pnc.log 2>&1 &
else
    ros2 launch ap1_bringup carla_sim.launch.py \
        map_bundle_dir:="$MAP_BUNDLE" \
        proposer_mode:="$MODE" \
        model_path:="$MODEL_PATH" \
        execution_provider:="$PROVIDER" \
        candidate_path_pub_topic:="$RELAY_TOPIC" \
        enable_viz:=false \
        >/tmp/ap1_sumo_pnc.log 2>&1 &
fi
PIDS+=("$!")
sleep 2

BRIDGE_ARGS=(
    --map-bundle-dir "$MAP_BUNDLE"
    --control-source "$CONTROL_SOURCE"
    --pacing-mode realtime
    --max-rtf "$RTF"
    --seed "$SEED"
)
if [[ $GUI -eq 1 ]]; then
    BRIDGE_ARGS+=(--gui)
fi
if [[ -n "$REMOTE_HOST" ]]; then
    BRIDGE_ARGS+=(--remote-host "$REMOTE_HOST")
fi
if [[ -n "$REMOTE_PORT" ]]; then
    BRIDGE_ARGS+=(--remote-port "$REMOTE_PORT")
fi

python3 -m simulation.bridge.sumo_bridge_node "${BRIDGE_ARGS[@]}" \
    >/tmp/ap1_sumo_bridge.log 2>&1 &
PIDS+=("$!")
sleep 2

if [[ "$SUITE" == "none" ]]; then
    echo "Interactive SUMO simulation running (Ctrl+C to stop). Logs in /tmp/ap1_sumo_*.log"
    wait
    exit 0
fi

RUNNER_ARGS=(
    --suite "$SUITE"
    --proposer-mode "$MODE"
    --map-bundle-dir "$MAP_BUNDLE"
    --enable-candidate-relay
    --out-json "${OUT_PREFIX}_${MODE}.json"
    --out-md "${OUT_PREFIX}_${MODE}.md"
)
if [[ "$CONTROL_SOURCE" == "trajectory" ]]; then
    RUNNER_ARGS+=(--planning-only)
fi

python3 -m simulation.scenarios.runner "${RUNNER_ARGS[@]}"

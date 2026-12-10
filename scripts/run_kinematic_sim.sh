#!/usr/bin/env bash
set -euo pipefail

# Fast headless 2D kinematic closed-loop runner (zero CARLA server, 5x-10x RTF).
# Runs the exact same AP1 PnC stack + Town01 map + S1-S5 scenarios in ~30-60s.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

MODE="onnx"
PROVIDER="cuda"
SUITE="all"
RTF="6.0"
MAP_BUNDLE="$REPO_ROOT/simulation/maps/carla_town01_v0.1"
OUT_PREFIX="/tmp/kinematic"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --mode) MODE="$2"; shift 2 ;;
        --provider) PROVIDER="$2"; shift 2 ;;
        --suite) SUITE="$2"; shift 2 ;;
        --rtf) RTF="$2"; shift 2 ;;
        --out-prefix) OUT_PREFIX="$2"; shift 2 ;;
        -h|--help)
            echo "Usage: scripts/run_kinematic_sim.sh [--mode onnx|mock] [--provider cpu|cuda] [--suite all|S1,S4] [--rtf 6.0]"
            exit 0
            ;;
        *) echo "Unknown option: $1" >&2; exit 1 ;;
    esac
done

PIDS=()
cleanup() {
    for pid in "${PIDS[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
}
trap cleanup EXIT INT TERM

if [[ ! -f "$MAP_BUNDLE/map.osm" ]]; then
    echo "ERROR: Missing $MAP_BUNDLE/map.osm." >&2
    echo "Generate it against a running CARLA server with:" >&2
    echo "  python3 simulation/tools/build_carla_map_bundle.py" >&2
    echo "Or, if you don't have CARLA access, download map.osm from Notion and place it in $MAP_BUNDLE/." >&2
    exit 1
fi

MODEL_PATH="$REPO_ROOT/src/planning/models/plant2.onnx"
if [[ "$MODE" == "onnx" ]]; then
    "$SCRIPT_DIR/fetch_plant2_model.sh" "$REPO_ROOT/src/planning/models"
fi

set +u
source /opt/ros/jazzy/setup.bash
source "$REPO_ROOT/install/setup.bash"
set -u

ros2 launch ap1_bringup carla_sim.launch.py \
    map_bundle_dir:="$MAP_BUNDLE" \
    proposer_mode:="$MODE" \
    model_path:="$MODEL_PATH" \
    execution_provider:="$PROVIDER" \
    candidate_path_pub_topic:=/ap1/planning/candidate_path_raw \
    enable_viz:=false \
    >/tmp/ap1_kinematic_pnc.log 2>&1 &
PIDS+=("$!")
sleep 2

python3 -m simulation.bridge.kinematic_bridge_node \
    --map-bundle-dir "$MAP_BUNDLE" \
    --pacing-mode realtime --max-rtf "$RTF" \
    >/tmp/ap1_kinematic_bridge.log 2>&1 &
PIDS+=("$!")
sleep 2

python3 -m simulation.scenarios.runner \
    --suite "$SUITE" \
    --proposer-mode "$MODE" \
    --enable-candidate-relay \
    --out-json "${OUT_PREFIX}_${MODE}.json" \
    --out-md "${OUT_PREFIX}_${MODE}.md"

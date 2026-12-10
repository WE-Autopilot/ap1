#!/usr/bin/env bash
set -euo pipefail

# Software-only AP1.26 ICD smoke test (headless, no CARLA or hardware required).
#
# Launches the locked PnC backend (`global_router_node`, `plant2_node` in mock
# mode, `trajectory_node`, `ap1_control`) against the checked-in routing map
# fixture, drives it with synthetic M&L / actuation / HCI inputs, and verifies
# all 6 AP1.26 ICD output topics plus the DRIVE -> HOLD_STOP transition.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEFAULT_WORKSPACE="$(cd "$SCRIPT_DIR/.." && pwd)"
WORKSPACE="${AP1_WORKSPACE:-$DEFAULT_WORKSPACE}"
LOG_DIR="${AP1_SMOKE_LOG_DIR:-/tmp/ap1-smoke}"
TIMEOUT_SEC="${AP1_SMOKE_TIMEOUT_SEC:-25}"
MAP_BUNDLE_DIR="${AP1_SMOKE_MAP_BUNDLE_DIR:-$WORKSPACE/src/planning/test/fixtures/test_routing_map_bundle}"

mkdir -p "$LOG_DIR"

PNC_PID=""
cleanup() {
    if [[ -n "$PNC_PID" ]]; then
        kill -TERM -- "-$PNC_PID" 2>/dev/null || kill "$PNC_PID" 2>/dev/null || true
        wait "$PNC_PID" 2>/dev/null || true
    fi
}
trap cleanup EXIT

cd "$WORKSPACE"

set +u
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -u

setsid ros2 launch ap1_bringup pnc_backend.launch.py \
    map_bundle_dir:="$MAP_BUNDLE_DIR" \
    proposer_mode:=mock \
    vehicle_profile:=kart \
    use_sim_time:=false \
    enable_viz:=false \
    > "$LOG_DIR/pnc_backend.log" 2>&1 &
PNC_PID="$!"

python3 "$WORKSPACE/scripts/synthetic_pnc_stimulus.py" \
    --timeout-s "$TIMEOUT_SEC" \
    | tee "$LOG_DIR/stimulus.log"

ros2 node list > "$LOG_DIR/nodes.txt" || true
ros2 topic list | sort > "$LOG_DIR/topics.txt" || true

echo
echo "AP1.26 ICD smoke test passed. Logs: $LOG_DIR"

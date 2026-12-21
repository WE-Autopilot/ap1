#!/usr/bin/env bash
set -euo pipefail

# One-command macOS/Linux launcher to watch AP1 planning run in native sumo-gui
# while ROS 2 (ap1_planning) runs inside the `planning-dev` Docker container.
#
# Examples:
#   ./scripts/dev_sumo_gui.sh                   # run S1,S6 at 1x realtime
#   ./scripts/dev_sumo_gui.sh --suite S1        # run S1 only
#   ./scripts/dev_sumo_gui.sh --suite sumo      # run full SUMO suite
#   ./scripts/dev_sumo_gui.sh --build           # force colcon rebuild first

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

SUITE="S1,S6"
MODE="mock"
RTF="1.0"
PORT="8813"
FORCE_BUILD=0
SERVICE="planning-dev"
MAP_REL="simulation/maps/sumo_planning_suite_v0.1"

usage() {
    cat <<EOF
Usage: scripts/dev_sumo_gui.sh [options]
  --suite <S1,S6|sumo|all|none>  Scenarios to run (default: S1,S6)
  --mode <mock|onnx>             PlanT 2.0 proposer mode (default: mock)
  --rtf <float>                  Real-time factor (default: 1.0)
  --port <int>                   TraCI TCP port (default: 8813)
  --service <name>               Dev container service (default: planning-dev)
  --build                        Force colcon build before running
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --suite) SUITE="$2"; shift 2 ;;
        --mode) MODE="$2"; shift 2 ;;
        --rtf) RTF="$2"; shift 2 ;;
        --port) PORT="$2"; shift 2 ;;
        --service) SERVICE="$2"; shift 2 ;;
        --build) FORCE_BUILD=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 1 ;;
    esac
done

# 1. Locate native sumo-gui
SUMO_GUI_BIN="$(command -v sumo-gui || true)"
if [[ -z "$SUMO_GUI_BIN" && -x "/Library/Frameworks/EclipseSUMO.framework/Versions/Current/EclipseSUMO/bin/sumo-gui" ]]; then
    SUMO_GUI_BIN="/Library/Frameworks/EclipseSUMO.framework/Versions/Current/EclipseSUMO/bin/sumo-gui"
fi
if [[ -z "$SUMO_GUI_BIN" ]]; then
    echo "ERROR: Could not find sumo-gui on PATH or in /Library/Frameworks/EclipseSUMO.framework." >&2
    exit 1
fi

SUMO_PID=""
cleanup() {
    if [[ -n "$SUMO_PID" ]]; then
        kill "$SUMO_PID" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

cd "$REPO_ROOT"

# 2. Ensure dev image exists locally, then start dev container (stop conflicting planning-cpu)
docker compose stop planning-cpu >/dev/null 2>&1 || true
DEV_IMAGE="$(docker compose --profile "$SERVICE" config --format json | python3 -c "import json,sys; print(json.load(sys.stdin)['services']['$SERVICE']['image'])")"
if ! docker image inspect "$DEV_IMAGE" >/dev/null 2>&1; then
    echo "Local dev image '$DEV_IMAGE' not found; building with docker buildx bake..."
    docker buildx bake -f docker/docker-bake.hcl --load "$SERVICE"
fi
if ! docker compose ps --status running --services | grep -qx "$SERVICE"; then
    echo "Starting $SERVICE container..."
    docker compose up -d "$SERVICE"
fi

# 3. Ensure ap1_planning is built and traci is installed inside the dev container
docker compose exec -T "$SERVICE" bash -c "
    set -eo pipefail
    source /opt/ros/\$ROS_DISTRO/setup.bash
    set -u
    if [[ '$FORCE_BUILD' == '1' || ! -f /ws/install/setup.bash ]]; then
        echo 'Building ap1_planning in $SERVICE...'
        cd /ws && colcon build --symlink-install --packages-up-to ap1_planning
    fi
    if ! python3 -c 'import traci' >/dev/null 2>&1; then
        echo 'Installing traci Python client in $SERVICE...'
        python3 -m pip install --quiet --break-system-packages traci
    fi
"

# 4. Launch native sumo-gui listening on TraCI TCP port
echo "Launching native sumo-gui on port $PORT..."
"$SUMO_GUI_BIN" \
    -c "$REPO_ROOT/$MAP_REL/scenario.sumocfg" \
    --step-length 0.02 \
    --xml-validation never \
    --remote-port "$PORT" \
    --start \
    >/tmp/ap1_sumo_gui.log 2>&1 &
SUMO_PID="$!"

# Wait briefly for sumo-gui to open the TCP port
for _ in $(seq 1 30); do
    if nc -z 127.0.0.1 "$PORT" >/dev/null 2>&1; then
        break
    fi
    sleep 0.2
done

# 5. Run SUMO closed-loop suite inside the dev container connected to host sumo-gui
echo "Running SUMO suite '$SUITE' ($MODE mode, ${RTF}x RTF)..."
docker compose exec -T "$SERVICE" bash -c "
    set -euo pipefail
    export PYTHONPATH=/ws:\${PYTHONPATH:-}
    /ws/scripts/run_sumo_sim.sh \
        --mode '$MODE' \
        --control-source trajectory \
        --map-bundle '/ws/$MAP_REL' \
        --suite '$SUITE' \
        --rtf '$RTF' \
        --remote-host host.docker.internal \
        --remote-port '$PORT'
"

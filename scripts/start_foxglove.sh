#!/usr/bin/env bash
set -euo pipefail

# One-command Foxglove WebSocket bridge for AP1 (mounts ap1_msgs, uses SUBNET + UDPv4).
# Uses native ros-jazzy-foxglove-bridge if installed, otherwise builds a cached
# local Docker image (`ap1-foxglove-bridge:jazzy`) once so subsequent starts take <1s.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
PORT="${FOXGLOVE_PORT:-8765}"
USE_SIM_TIME="${USE_SIM_TIME:-true}"
IMAGE_NAME="ap1-foxglove-bridge:jazzy"
CONTAINER_NAME="ap1-foxglove-bridge"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --port) PORT="$2"; shift 2 ;;
        --no-sim-time) USE_SIM_TIME="false"; shift ;;
        -h|--help)
            echo "Usage: scripts/start_foxglove.sh [--port 8765] [--no-sim-time]"
            exit 0
            ;;
        *) echo "Unknown option: $1" >&2; exit 1 ;;
    esac
done

print_urls() {
    echo "Foxglove WebSocket URLs (import docs/foxglove_pnc_layout.json):"
    for ip in $(hostname -I 2>/dev/null || true); do
        [[ "$ip" == *:* ]] && continue
        [[ "$ip" == 172.17.* ]] && continue
        echo "  ws://${ip}:${PORT}"
    done
}

# Prefer native installation when available
set +u
source /opt/ros/jazzy/setup.bash
[[ -f "$REPO_ROOT/install/setup.bash" ]] && source "$REPO_ROOT/install/setup.bash"
set -u

if ros2 pkg prefix foxglove_bridge >/dev/null 2>&1; then
    print_urls
    exec ros2 run foxglove_bridge foxglove_bridge --ros-args \
        -p "port:=${PORT}" -p address:=0.0.0.0 -p "use_sim_time:=${USE_SIM_TIME}"
fi

# Build cached local image once so apt-get never re-runs
if ! docker image inspect "$IMAGE_NAME" >/dev/null 2>&1; then
    echo "Building cached $IMAGE_NAME image (one-time)..."
    docker build -t "$IMAGE_NAME" - <<'EOF'
FROM ros:jazzy-ros-base
RUN apt-get update -qq && \
    apt-get install -y -qq --no-install-recommends \
      ros-jazzy-foxglove-bridge ros-jazzy-vision-msgs && \
    rm -rf /var/lib/apt/lists/*
EOF
fi

docker rm -f "$CONTAINER_NAME" >/dev/null 2>&1 || true
print_urls

exec docker run --rm --name "$CONTAINER_NAME" --network host --ipc host \
    -v "$REPO_ROOT/install:/ws/install:ro" \
    -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
    "$IMAGE_NAME" bash -c \
    "source /opt/ros/jazzy/setup.bash && \
     [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash; \
     exec ros2 run foxglove_bridge foxglove_bridge --ros-args \
       -p port:=${PORT} -p address:=0.0.0.0 -p use_sim_time:=${USE_SIM_TIME}"

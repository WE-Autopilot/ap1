# Checks to run before anything slow, for scripts that drive the AP1 stack.
# Source this file, then call the functions; each one exits with a clear
# message if its check fails, so a long run never dies 20 minutes in.
#
#   source "$AP1/scripts/lib/preflight.sh"
#   source_ros "$AP1"
#   require_pkg lio_sam "lio_sam isn't built (see SETUP.md, LIO-SAM)"
#
# Used by scripts/map_carla.sh.

die() { echo "error: $*" >&2; exit 1; }

# Source ROS 2 Jazzy, then the workspace at $1 (ROS's setup files trip `set -u`).
source_ros() {
    local ws="$1" had_u=0
    [[ $- == *u* ]] && had_u=1
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash || die "ROS 2 Jazzy not found at /opt/ros/jazzy"
    # shellcheck disable=SC1091
    source "$ws/install/setup.bash" 2>/dev/null || die "workspace not built: run colcon build in $ws"
    if [[ $had_u -eq 1 ]]; then set -u; fi
}

# require_pkg <ros package> <message if it isn't built>
require_pkg() {
    ros2 pkg prefix "$1" >/dev/null 2>&1 || die "$2"
}

# require_python_module <module> <message if it can't be imported>
require_python_module() {
    python3 -c "import $1" 2>/dev/null || die "$2"
}

# warn_low_disk <dir> <min GB>: a warning, not an error (short runs need little).
warn_low_disk() {
    local free_gb
    free_gb=$(df -BG --output=avail "$1" | tail -1 | tr -dc '0-9')
    if [[ "$free_gb" -lt "$2" ]]; then
        echo "warning: only ${free_gb} GB free in $1; long drives make big bags" >&2
    fi
}

# stop_leftovers <pgrep -f pattern> <what, for the message>: Ctrl+C them, then
# kill whatever is still running 3 s later. Leftovers from an earlier run would
# publish into this one.
stop_leftovers() {
    if pgrep -f "$1" >/dev/null; then
        echo "Stopping leftover $2 from an earlier run..."
        pkill -INT -f "$1" || true
        sleep 3
        pkill -KILL -f "$1" || true
    fi
}

# wait_for_exit <pgrep -f pattern> <max seconds>: wait until nothing matches.
wait_for_exit() {
    local _
    for _ in $(seq "$2"); do
        pgrep -f "$1" >/dev/null || return 0
        sleep 1
    done
}

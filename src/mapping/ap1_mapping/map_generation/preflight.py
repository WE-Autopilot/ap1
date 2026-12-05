"""
preflight.py · Setup checks to run before anything slow.

  Use:        from ap1_mapping.map_generation.preflight import require_ros, require_pkg
              require_ros()
              require_pkg('lio_sam', "lio_sam isn't installed (it's prebuilt in the mapping and all-dev images)")
  Provides:   die, require_ros, require_pkg, require_python_module,
              warn_low_disk, stop_leftovers, wait_for_exit
  Used by:    map_bag.py, map_carla.py

Each check exits with a message saying how to fix it, so a long run never dies
20 minutes in on something we could have caught up front.
"""
import importlib.util
import os
import pathlib
import shutil
import subprocess
import sys
import time


def die(msg):
    sys.exit(f'error: {msg}')


def env_dir(name):
    """The folder in $AP1_BAGS / $AP1_MAPS. The mapping and all-dev images set them to
    /ws/bags and /ws/maps, which compose mounts from the repo's bags/ and maps/."""
    if not os.environ.get(name):
        die(f'${name} isn\'t set: run this in a mapping or all-dev container (their images set it)')
    return pathlib.Path(os.environ[name])


def require_ros():
    """ROS must already be sourced in this terminal; we don't source it for you."""
    if not os.environ.get('ROS_DISTRO') or shutil.which('ros2') is None:
        die('ROS 2 isn\'t sourced in this terminal. Run:\n'
            '  source /opt/ros/jazzy/setup.bash\n'
            '  source install/setup.bash   # from the workspace root')
    if importlib.util.find_spec('rclpy') is None:
        die(f'this Python ({sys.executable}) can\'t import rclpy. ROS needs the system Python: '
            'deactivate any venv (e.g. perception\'s) or run with /usr/bin/python3')


def require_pkg(pkg, msg):
    """The ROS package must be built and on the sourced path."""
    found = subprocess.run(['ros2', 'pkg', 'prefix', pkg],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
    if not found:
        die(msg)


def require_python_module(module, msg):
    if importlib.util.find_spec(module) is None:
        die(msg)


def warn_low_disk(path, min_gb):
    """A warning, not an error: short runs need little space."""
    free_gb = shutil.disk_usage(path).free / 1e9
    if free_gb < min_gb:
        print(f'warning: only {free_gb:.0f} GB free in {path}; long drives make big bags', file=sys.stderr)


def _running(pattern):
    return subprocess.run(['pgrep', '-f', pattern], stdout=subprocess.DEVNULL).returncode == 0


def stop_leftovers(pattern, what):
    """Ctrl+C anything matching pattern (pgrep -f), then kill what's left 3 s later.
    Leftovers from an earlier run would publish into this one."""
    if _running(pattern):
        print(f'Stopping leftover {what} from an earlier run...')
        subprocess.run(['pkill', '-INT', '-f', pattern])
        time.sleep(3)
        subprocess.run(['pkill', '-KILL', '-f', pattern])


def wait_for_exit(pattern, max_s):
    """Wait until nothing matches pattern, for at most max_s seconds."""
    for _ in range(max_s):
        if not _running(pattern):
            return
        time.sleep(1)

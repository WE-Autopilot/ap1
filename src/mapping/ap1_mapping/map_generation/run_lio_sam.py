#!/usr/bin/env python3

"""
run_lio_sam.py · Run ONE bag through LIO-SAM and save the map and trajectories.

  Run:        ros2 run ap1_mapping run_lio_sam --bag <path> --params <yaml> --output <dir> [options]
  Input:      a rosbag2 folder with LiDAR + IMU, a LIO-SAM params file,
              optionally a mounts YAML (--mounts) and ground truth (--ground-truth)
  Output:     <output>/ map/*.pcd, lio_sam_trajectory.tum, lio_sam_optimized_trajectory.tum,
              ground_truth_trajectory.tum (with --ground-truth), lio_sam.log,
              runtime_ms.csv (time per scan), cpu.csv (CPU and memory per LIO-SAM node)
  Calls:      ros2 launch <pkg> <launch file> (LIO-SAM), ros2 bag play, the /lio_sam/save_map service
  Called by:  you; map_bag (as `python -m ap1_mapping.map_generation.run_lio_sam`), which picks
              the params, mounts and ground truth for you
  Needs:      ROS 2 + the workspace sourced (LIO-SAM built); it inherits that environment

Details below. Usually you want map_bag instead: it wraps this with checks,
a run folder and a summary.

Unified entry point for running ROS 2 bags through LIO-SAM.

This script automates the LIO-SAM mapping pipeline, from launching the
required ROS 2 nodes to processing a bag and exporting the pcd and tum.

Features:
- Accepts a ROS 2 bag path, parameter file, playback rate, and output directory.
- Supports configurable ROS 2 launch packages and launch files.
- Launches and monitors LIO-SAM during bag playback.
- Checks odometry health during processing.
- Saves the accumulated point cloud map as PCD files.
- Records log in the specified output directory as lio_sam.log.
- Exports the live and optimized LIO-SAM trajectories in TUM format.
- Optionally records and exports ground-truth odometry in TUM format.
- Cleans up launched processes and ROS 2 nodes after execution.

Usage:
ros2 run ap1_mapping run_lio_sam --help

Example:
ros2 run ap1_mapping run_lio_sam \
    --bag <path>/paper_dataset \
    --params /config/params.yaml \
    --rate 0.5 \
    --output <path>/results
Note: Example #1 uses the stock run.launch.py from LIOSAM.
While Example #2 uses the carla bag dedicated launch script.

Example #2 (for CARLA filtered bags; add --mounts <yaml> to publish the sensor
mounts from a file instead of the bag's /tf_static):
ros2 run ap1_mapping run_lio_sam \
    --bag <path>/<bag>_filtered \
    --params $(ros2 pkg prefix ap1_mapping)/share/ap1_mapping/config/lio_sam_carla.yaml \
    --launch-pkg ap1_mapping \
    --launch-file lio_sam_carla.launch.py \
    --rate 0.5 \
    --output <path>/results \
    --ground-truth

Requirements:
- ROS 2 Jazzy
- LIO-SAM built in the AP1 workspace
- A compatible ROS 2 bag containing LiDAR and IMU data
- A corresponding LIO-SAM parameter file

Output:
- PCD map files
- LIO-SAM live trajectory
- LIO-SAM optimized trajectory
- Optional ground-truth trajectory (add --ground-truth in args)
- LIO-SAM execution log (should be in output directory)
"""

import argparse
import csv
import struct
import sys
from pathlib import Path
import subprocess
import time
import os
import signal

import threading
import psutil
import rclpy

from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from lio_sam.msg import CloudInfo
from nav_msgs.msg import Odometry, Path as RosPath

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10
)

# Columns of the two CSV files; evaluate_run.py reads them by name.
RUNTIME_COLUMNS = ("stamp", "ms")
CPU_COLUMNS = ("t", "node", "cpu_percent", "rss_mb")


def cloud_info_stamp(raw):
    """Header stamp of a serialized CloudInfo, without decoding its point clouds.

    Bytes 0-3 say how the message is encoded; the stamp (sec, nanosec) comes right after.
    """
    sec, nanosec = struct.unpack_from("<iI", raw, 4)
    return f"{sec}.{nanosec:09d}"


def sample_cpu(samples, stop, period=0.5):
    """Append (t, node, cpu %, memory MB) per LIO-SAM process every period s, until stop is set.

    100 % is one full CPU core.
    """
    start = time.monotonic()
    seen = set()
    while not stop.wait(period):
        for process in psutil.process_iter(["name"]):   # reuses its Process objects, which cpu_percent() needs
            name = process.info["name"]
            if not name.startswith("lio_sam_"):
                continue
            try:
                cpu, rss = process.cpu_percent(), process.memory_info().rss / 1e6
            except psutil.NoSuchProcess:
                continue
            if process.pid in seen:   # the first reading has nothing to compare with: always 0
                samples.append((round(time.monotonic() - start, 2), name, cpu, round(rss, 1)))
            seen.add(process.pid)


def save_csv(path, columns, rows):
    with open(path, "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(columns)
        writer.writerows(rows)
    print(f"Saved {len(rows)} rows to {path}")


class TrajectoryRecorder(Node):

    def __init__(self, record_ground_truth=False):
        super().__init__("trajectory_recorder")

        self.lio_trajectory = []
        self.gt_trajectory = []
        self.optimized_trajectory = []

        self.last_odom_time = None

        # Time per scan: when each scan reached mapOptimization, until its odometry comes out
        self.scan_times = {}
        self.runtime_ms = []

        self.lock = threading.Lock()

        # mapOptimization's input. raw: we only need the stamp, not the point clouds
        self.cloud_info_subscription = self.create_subscription(
            CloudInfo,
            "/lio_sam/feature/cloud_info",
            self.cloud_info_callback,
            qos,
            raw=True
        )

        # Subscribe to LIO-SAM odometry
        self.lio_subscription = self.create_subscription(
            Odometry,
            "/lio_sam/mapping/odometry",
            self.lio_callback,
            qos
        )

        # Subscribe to optimized LIO-SAM path
        self.path_subscription = self.create_subscription(
            RosPath,
            "/lio_sam/mapping/path",
            self.path_callback,
            qos
        )

        # Optionally subscribe to CARLA ground truth
        self.gt_subscription = None

        if record_ground_truth:
            self.gt_subscription = self.create_subscription(
                Odometry,
                "/ground_truth/odometry",
                self.gt_callback,
                qos
            )

        self.get_logger().info(
            "Trajectory recorder initialized."
        )

    def extract_pose(self, msg):
        """Extract timestamp, position and orientation."""

        stamp = msg.header.stamp

        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation

        # Preserve the original ROS timestamp precision
        timestamp = f"{stamp.sec}.{stamp.nanosec:09d}"

        return [
            timestamp,
            position.x,
            position.y,
            position.z,
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w
        ]

    def cloud_info_callback(self, raw):
        """Remember when a scan reached mapOptimization."""

        with self.lock:
            self.scan_times[cloud_info_stamp(raw)] = time.monotonic()

    def lio_callback(self, msg):
        """Record LIO-SAM odometry, its last received time and the scan's processing time."""

        with self.lock:
            self.last_odom_time = time.monotonic()

            pose = self.extract_pose(msg)
            self.lio_trajectory.append(pose)

            # Scans that mapOptimization skips never get an odometry, so they aren't counted
            arrived = self.scan_times.pop(pose[0], None)
            if arrived is not None:
                self.runtime_ms.append((pose[0], (self.last_odom_time - arrived) * 1000))

    def gt_callback(self, msg):
        """Record ground-truth odometry."""

        with self.lock:
            self.gt_trajectory.append(
                self.extract_pose(msg)
            )

    def path_callback(self, msg):
        """Store the latest optimized LIO-SAM path."""

        trajectory = []

        for pose_stamped in msg.poses:
            stamp = pose_stamped.header.stamp
            pose = pose_stamped.pose

            timestamp = f"{stamp.sec}.{stamp.nanosec:09d}"

            trajectory.append([
                timestamp,
                pose.position.x,
                pose.position.y,
                pose.position.z,
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w
            ])

        with self.lock:
            self.optimized_trajectory = trajectory

    def check_health(self, timeout=30):
        """Wait until LIO-SAM starts publishing odometry."""

        start_time = time.monotonic()

        while time.monotonic() - start_time < timeout:

            with self.lock:
                if self.last_odom_time is not None:
                    print("[INFO] LIO-SAM is publishing odometry.")
                    return True

            time.sleep(0.1)

        print("[ERROR] LIO-SAM did not publish odometry within timeout.")
        return False

    def wait_for_idle(self, idle_timeout=3.0, max_wait=60.0):
        """Wait until LIO-SAM stops publishing odometry."""

        start_time = time.monotonic()

        with self.lock:
            if self.last_odom_time is None:
                print("[ERROR] No odometry received.")
                return False

        while time.monotonic() - start_time < max_wait:

            with self.lock:
                idle_time = time.monotonic() - self.last_odom_time

            if idle_time >= idle_timeout:
                print(
                    f"[INFO] LIO-SAM has been idle for "
                    f"{idle_time:.1f} seconds."
                )
                return True

            time.sleep(0.1)

        print("[ERROR] LIO-SAM did not become idle within timeout.")
        return False

    def save_trajectory(self, trajectory, output_file):
        """Save a trajectory in TUM format."""

        if not trajectory:
            raise RuntimeError(
                f"No trajectory data received for {output_file.name}"
            )

        with open(output_file, "w") as file:

            for pose in trajectory:

                timestamp = pose[0]

                values = " ".join(
                    f"{value:.9f}" for value in pose[1:]
                )

                file.write(f"{timestamp} {values}\n")

        print(
            f"Saved {len(trajectory)} poses to {output_file}"
        )

    def export_trajectories(self, output_dir, record_ground_truth=False):

        with self.lock:
            lio_data = list(self.lio_trajectory)
            optimized_data = list(self.optimized_trajectory)
            gt_data = list(self.gt_trajectory)
            runtime = list(self.runtime_ms)

        # Export live LIO-SAM odometry
        lio_file = output_dir / "lio_sam_trajectory.tum"
        self.save_trajectory(lio_data, lio_file)

        # Export optimized LIO-SAM path
        optimized_file = output_dir / "lio_sam_optimized_trajectory.tum"
        self.save_trajectory(optimized_data, optimized_file)

        # Export ground truth if processing a CARLA bag
        if record_ground_truth:
            gt_file = output_dir / "ground_truth_trajectory.tum"
            self.save_trajectory(gt_data, gt_file)

        save_csv(output_dir / "runtime_ms.csv", RUNTIME_COLUMNS, runtime)

        print("Trajectory export completed.")

def start_trajectory_recorder(record_ground_truth=False):

    if not rclpy.ok():
        rclpy.init()

    recorder = TrajectoryRecorder(
        record_ground_truth=record_ground_truth
    )

    executor = SingleThreadedExecutor()
    executor.add_node(recorder)

    recorder_thread = threading.Thread(
        target=executor.spin,
        daemon=True
    )

    recorder_thread.start()

    return recorder, executor, recorder_thread


def stop_trajectory_recorder(
    recorder,
    executor,
    recorder_thread
):

    executor.shutdown(timeout_sec=5)

    recorder_thread.join(timeout=5)

    executor.remove_node(recorder)
    recorder.destroy_node()

def parse_arguments():
    parser = argparse.ArgumentParser(
        description="Run LIO-SAM on a ROS 2 bag."
    )

    parser.add_argument(
        "--bag",
        required=True,
        help="Path to the ROS 2 bag directory."
    )

    parser.add_argument(
        "--params",
        required=True,
        help="Path to the LIO-SAM parameter YAML file."
    )

    parser.add_argument(
        "--rate",
        type=float,
        default=0.5,
        help="Bag playback rate (default: 0.5)."
    )

    parser.add_argument(
        "--output",
        required=True,
        help="Directory where results will be saved."
    )

    parser.add_argument(
        "--ground-truth",
        action="store_true",
        help="Also record CARLA ground-truth odometry."
    )

    parser.add_argument(
        "--mounts",
        help="Sensor mounts YAML. The launch publishes it on /tf_static and the "
             "bag's own /tf_static is not played (needs a launch file with a "
             "mounts_file argument, e.g. ap1_mapping lio_sam_carla.launch.py)."
    )

    parser.add_argument(
        "--launch-pkg",
        default="lio_sam",
        help="ROS 2 package containing the launch file"
    )

    parser.add_argument(
        "--launch-file",
        default="run.launch.py",
        help="ROS 2 launch file to execute"
    )

    return parser.parse_args()


def validate_inputs(args):
    bag_path = Path(args.bag)
    params_path = Path(args.params)

    # Check that the bag exists
    if not bag_path.exists() or not bag_path.is_dir():
        raise FileNotFoundError(f"Bag directory not found: {bag_path}")

    # Check that the parameter file exists
    if not params_path.exists() or not params_path.is_file():
        raise FileNotFoundError(f"Parameter file not found: {params_path}")

    # Validate playback rate
    if args.rate <= 0:
        raise ValueError("Playback rate must be greater than 0.")

    mounts_path = None
    if args.mounts:
        mounts_path = Path(args.mounts)
        if not mounts_path.is_file():
            raise FileNotFoundError(f"Mounts file not found: {mounts_path}")
        mounts_path = mounts_path.resolve()

    return bag_path.resolve(), params_path.resolve(), mounts_path


def create_output_directory(output_path):
    output_dir = Path(output_path)
    output_dir.mkdir(parents=True, exist_ok=True)

    return output_dir.resolve()


def start_pipeline(
    bag_path,
    params_path,
    rate,
    output_dir,
    launch_pkg,
    launch_file,
    record_ground_truth=False,
    mounts_path=None,
):

    print("Starting LIO-SAM pipeline...")

    # Task 2: Launch LIO-SAM
    lio_process = launch_lio_sam(
        params_path,
        launch_pkg,
        launch_file,
        output_dir,
        mounts_path
    )

    if lio_process.poll() is not None:
        raise RuntimeError(
            f"LIO-SAM exited unexpectedly (Task 2: while launching LIO-SAM): "
            f"{lio_process.returncode}"
        )

    print("LIO-SAM is running.")

    # Task 5: Start trajectory recording BEFORE playback
    recorder, recorder_executor, recorder_thread = (
        start_trajectory_recorder(record_ground_truth)
    )

    cpu_samples = []
    stop_sampling = threading.Event()
    cpu_thread = threading.Thread(target=sample_cpu, args=(cpu_samples, stop_sampling), daemon=True)
    cpu_thread.start()

    try:

        # Task 3: Play bag
        bag_process = play_bag(
            bag_path,
            rate,
            lio_process,
            recorder,
            exclude_tf_static=mounts_path is not None
        )

        print("Bag playback completed.")
        stop_sampling.set()
        cpu_thread.join()

        # Check LIO-SAM is still running
        if lio_process.poll() is not None:
            raise RuntimeError(
                f"LIO-SAM exited unexpectedly (Task 3: While playing bag): "
                f"{lio_process.returncode}"
            )

        # Wait for final odometry messages
        if not recorder.wait_for_idle(
            idle_timeout=3.0,
            max_wait=60.0
        ):
            raise RuntimeError(
                "LIO-SAM did not finish processing in time."
            )

        # Task 4: Save map
        saved_maps = save_map(output_dir)

        # Task 5: Export trajectories
        recorder.export_trajectories(
            output_dir,
            record_ground_truth
        )
        save_csv(output_dir / "cpu.csv", CPU_COLUMNS, cpu_samples)

        return lio_process, bag_process, saved_maps

    finally:

        stop_sampling.set()

        stop_trajectory_recorder(
            recorder,
            recorder_executor,
            recorder_thread
        )

        if rclpy.ok():
            rclpy.shutdown()

        if lio_process.poll() is None:  
            try:  
                os.killpg(lio_process.pid, signal.SIGINT)  
            except ProcessLookupError:  
                pass


def launch_lio_sam(params_path, launch_pkg, launch_file, output_dir, mounts_path=None):
    """
    Launch LIO-SAM using the supplied parameter file.

    Saves LIO-SAM output to lio_sam.log.
    Returns the subprocess.Popen object.
    """

    print("Launching LIO-SAM...")

    # Create output directory if necessary
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    # Log file location
    log_path = output_dir / "lio_sam.log"

    # The ROS 2 launch command. It inherits this process's environment, so ROS
    # and the workspace must already be sourced (map_bag.py checks that).
    command = [
        "ros2", "launch", launch_pkg, launch_file,
        f"params_file:={params_path}",
    ]
    if mounts_path is not None:
        command.append(f"mounts_file:={mounts_path}")
    # No display (e.g. a container): rviz2 would only fill the log with errors
    if not os.environ.get("DISPLAY"):
        command.append("rviz:=false")

    # Start LIO-SAM as a separate process
    with open(log_path, "w") as log_file:
        process = subprocess.Popen(
            command,
            stdout=log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    print(f"LIO-SAM started (PID: {process.pid})")
    print(f"LIO-SAM log: {log_path}")

    return process


def play_bag(bag_path, rate, lio_process, recorder, exclude_tf_static=False):

    print("Waiting for LIO-SAM to initialize...")

    time.sleep(5)

    if lio_process.poll() is not None:
        raise RuntimeError(
            f"LIO-SAM exited before bag playback. "
            f"Exit code: {lio_process.returncode}"
        )

    print("Starting ROS 2 bag playback...")

    command = [
        "ros2",
        "bag",
        "play",
        str(bag_path),
        "--clock",
        "--rate",
        str(rate),
        "--disable-keyboard-controls"
    ]
    if exclude_tf_static:
        # The mounts come from the launch file (--mounts), not the bag.
        command += ["--exclude-topics", "/tf_static"]

    bag_process = subprocess.Popen(command)

    print(f"Bag playback started (PID: {bag_process.pid})")

    # Verify LIO-SAM starts publishing odometry
    if not recorder.check_health(timeout=30):
        bag_process.terminate()
        bag_process.wait()
        raise RuntimeError("LIO-SAM failed its health check.")
    print("[DEBUG] Health check passed. Waiting for bag completion...")

    # Wait for playback to finish
    return_code = bag_process.wait()

    if return_code != 0:
        raise RuntimeError(
            f"Bag playback failed with exit code {return_code}"
        )

    print("Bag playback completed successfully.")

    return bag_process



def save_map(output_dir, resolution=0.2):
    """
    Request LIO-SAM to save its accumulated point cloud map
    inside the WSL filesystem.
    """

    output_dir = Path(output_dir).expanduser().resolve()
    map_dir = output_dir / "map"

    # LIO-SAM concatenates HOME directly with destination.
    destination = "/" + os.path.relpath(map_dir, Path.home()).lstrip("/")

    saved_map_dir = Path(str(Path.home()) + destination)

    request = (
        f"{{resolution: {resolution}, "
        f"destination: '{destination}'}}"
    )

    print("Requesting LIO-SAM to save map...")
    print(f"Output directory: {map_dir}")
    print(f"LIO-SAM save directory: {saved_map_dir}")

    # Inherits the sourced environment, like launch_lio_sam().
    command = ["ros2", "service", "call", "/lio_sam/save_map", "lio_sam/srv/SaveMap", request]

    try:
        result = subprocess.run(
            command,
            capture_output=True,
            text=True,
            timeout=120
        )
    except subprocess.TimeoutExpired:
        raise RuntimeError("Map saving timed out.")

    if result.returncode != 0:
        raise RuntimeError(
            f"Map saving failed:\n{result.stderr}"
        )

    print(result.stdout)

    pcd_files = list(saved_map_dir.glob("*.pcd"))

    if not pcd_files:
        raise RuntimeError(
            f"No PCD files generated in {saved_map_dir}"
        )

    print("\nMap files generated successfully:")

    for pcd_file in pcd_files:
        print(f"Generated: {pcd_file}")

    return pcd_files



def main():
    try:
        
        args = parse_arguments()

        bag_path, params_path, mounts_path = validate_inputs(args)

        output_dir = create_output_directory(args.output)

        start_pipeline(
            bag_path,
            params_path,
            args.rate,
            output_dir,
            args.launch_pkg,
            args.launch_file,
            record_ground_truth=args.ground_truth,
            mounts_path=mounts_path,
        )

    except (FileNotFoundError, ValueError, OSError, RuntimeError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()

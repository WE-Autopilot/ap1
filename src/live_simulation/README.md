# AP1 Live Simulation (`ap1_live_simulation`)

Standalone CARLA 0.9.16 → ROS 2 live sensor container, modelled on WATonomous's
`simulation` module and separated from Mapping & Localization's offline bag
recorder (`ap1_mapping/simulation`).

CARLA stays completely out of AP1's deploy and perception/control/planning dev
images. This container runs **alongside** any module container using
`network_mode: host` + `ipc: host` so ROS 2 DDS discovery connects straight to
`perception-dev-*`, `all-dev-*`, and Foxglove while talking to your host CARLA
server on `localhost:2000` (or `$CARLA_HOST:2000`).

## Scope & Extension Boundary

- **Implemented now (`carla_perception_node`):** read-only front RGB camera,
  roof LiDAR (stitched 360° 10 Hz `XYZIRT` sweeps), `/clock`, and `/tf_static`.
- **Out of scope for Perception (clean extension slots):**
  - `carla_control` (P&C `VehicleCommand` actuation back into CARLA)
  - `carla_localization` / `carla_scenarios` (M&L / system-level simulation)

## Startup Sensor & Mount Configs (`config/`)

All hardware specs and extrinsics live in startup YAML files mounted read-only
into the container, so changing sensor specs or mount poses needs **no image
rebuild**:

| File | Purpose |
|---|---|
| [config/mounts.yaml](config/mounts.yaml) | Single source of truth for sensor poses relative to `base_link` (same schema as M&L's `mounts.yaml`, shared with sensor association and the build team) |
| [config/see3cam_24cug.yaml](config/see3cam_24cug.yaml) | Front camera: e-con Systems See3CAM_24CUG (AR0234CS global shutter), `1920×1080 @ 20 Hz`, `104.6°` HFOV (`3.0 mm F/2.8` M12 lens) |
| [config/airy_lite.yaml](config/airy_lite.yaml) | Roof LiDAR: RoboSense Airy Lite, 24 beams `[-11.5°, +33.5°]`, `10 Hz`, `0.6°` azimuth resolution, `40 m` range |
| [config/simulation.yaml](config/simulation.yaml) | Default launch parameters (host/port, ego spawn/autopilot, sensor toggles) |

### Official AP1.26 ICD Topics & TF Tree

| Topic | Type | Rate | Frame |
|---|---|---|---|
| `/sensing/camera/front/image_raw` | `sensor_msgs/Image` (`bgr8`) | 20 Hz | `camera_link_optical` |
| `/sensing/camera/front/camera_info` | `sensor_msgs/CameraInfo` | 20 Hz | `camera_link_optical` |
| `/sensing/lidar/pointcloud` | `sensor_msgs/PointCloud2` (`XYZIRT`, 24 B/pt) | 10 Hz | `lidar_link` |
| `/tf_static` | `tf2_msgs/TFMessage` (latched) | static | `base_link → lidar_link`, `imu_link`, `camera_link → camera_link_optical` |
| `/clock` | `rosgraph_msgs/Clock` | sim tick | — |

### Extrinsics Handoff (Build Team)

| Transform | `xyz` (m, ROS) | `rpy` (deg, ROS) | Source |
|---|---|---|---|
| `base_link → lidar_link` | `[0.0, 0.0, 2.5]` | `[0, 0, 0]` | `[est]` roof-mounted (matches M&L `mounts.yaml`) |
| `base_link → imu_link` | `[0.0, 0.0, 1.5]` | `[0, 0, 0]` | `[est]` centred (matches M&L `mounts.yaml`) |
| `base_link → camera_link` | `[0.25, 0.0, 2.35]` | `[0, 0, 0]` | `[est]` front-roof, 25 cm forward & 15 cm below LiDAR |
| `camera_link → camera_link_optical` | `[0.0, 0.0, 0.0]` | `(-90, 0, -90)` | Fixed REP 103 optical rotation (`q=[-0.5, 0.5, -0.5, 0.5]`) |

When CAD / measured positions are ready, update [config/mounts.yaml](config/mounts.yaml)
and replace `[est]` with the measurement source.

## Quickstart

1. **Start CARLA 0.9.16 on your host** (headless or windowed, listening on port `2000`):
   ```bash
   /home/tygo/CARLA_0.9.16/CarlaUE4.sh -RenderOffScreen
   ```
2. **Build the standalone `live-simulation` image once** (from repo root):
   ```bash
   docker buildx bake -f docker/docker-bake.hcl --load live-simulation
   ```
3. **Run it alongside your perception container:**
   ```bash
   # Attach to an existing `hero` vehicle in CARLA:
   docker compose up live-simulation

   # Or spawn a Tesla Model 3 ego on autopilot with optional NPC traffic:
   docker compose run --rm live-simulation \
     ros2 launch ap1_live_simulation live_simulation.launch.py \
     spawn_ego:=true autopilot:=true npc_vehicles:=15 npc_walkers:=15
   ```
4. **Point perception nodes at the ICD front camera topics** (until perception defaults switch from legacy RealSense topics):
   ```bash
   # road_seg_node (`ros2 launch` does not accept --ros-args, so use `ros2 run` with --params-file):
   ros2 run ap1_perception road_seg_node --ros-args \
     --params-file /ws/install/ap1_perception/share/ap1_perception/config/road_seg.yaml \
     -p image_topic:=/sensing/camera/front/image_raw \
     -p camera_info_topic:=/sensing/camera/front/camera_info

   # yolo_node (uses parameters in yolo.yaml):
   ros2 run ap1_perception yolo_node --ros-args \
     --params-file /ws/install/ap1_perception/share/ap1_perception/config/yolo.yaml \
     -p image_topic:=/sensing/camera/front/image_raw
   ```

## Foxglove Web Visualization (No Desktop App Needed)

`ros-jazzy-foxglove-bridge` is installed in `docker/base.Dockerfile` (matching
M&L commit `fcbb1e0`), so every container can expose the ROS 2 graph on
`ws://127.0.0.1:8765` over host networking.

1. Start the bridge inside your running dev container (after `colcon build` so
   `ap1_msgs` is available):
   ```bash
   ros2 launch foxglove_bridge foxglove_bridge_launch.xml
   ```
2. Open [https://app.foxglove.dev](https://app.foxglove.dev) in Chrome/Firefox
   → **Open connection → Foxglove WebSocket** → `ws://127.0.0.1:8765`.
   *(If connecting to a remote car IP, forward the port via
   `ssh -L 8765:localhost:8765 <car>` so the browser still connects to `localhost`.)*
3. Import [foxglove/perception_live.json](foxglove/perception_live.json)
   (**Layouts → Import from file**). It includes:
   - Front camera (`/sensing/camera/front/image_raw`) with an embedded **User Script**
     that converts live `/ap1/perception/objects_2d` (`vision_msgs/Detection2DArray`)
     into `foxglove.ImageAnnotations` in the browser (zero extra ROS nodes), plus
     support for baked `/ap1/perception/objects_2d_annotations` bags.
   - Road segmentation (`/ap1/perception/road_seg/class_map`) with a `turbo` colormap (`0..18`).
   - 3D scene (`base_link`) with `/sensing/lidar/pointcloud`, ground/non-ground clouds,
     `/tf_static`, camera frustum, and `/ground_truth/markers`.

## Unit Tests (No CARLA or ROS 2 Required)

```bash
python3 -m pytest src/live_simulation/test
```

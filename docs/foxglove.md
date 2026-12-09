# Foxglove

Use Foxglove Desktop to inspect the live ROS 2 graph for any AP1 subsystem.
Foxglove Bridge exposes the nodes and topics it discovers over a WebSocket.
One bridge can visualize multiple subsystems that share a ROS graph.

1. Ask a team admin for an invite to the team's Foxglove organization and accept
   it. Direct live connections require a Developer seat. See [Foxglove seat types](https://docs.foxglove.dev/docs/security/seat-types).
2. [Download Foxglove Desktop](https://foxglove.dev/download) for your OS.
   Open the app, sign in with the invited account, and select the team's
   organization.

## 1. Start your subsystem

Use the setup and launch instructions for the subsystem you want to inspect.
Start any nodes or bag playback that should supply data to Foxglove.

### Docker

Follow the platform setup below, then complete the [AP1 Docker setup](../docker/README.md#setup).
AP1 Compose services use host networking. Choose a running service that shares
the ROS graph you want to inspect as the host for the bridge.

- **Linux**. Use Docker Engine on your Linux host.
- **Windows (WSL 2)**. Follow the [AP1 WSL 2 setup](../docker/README.md#windows-wsl-2)
  and run all Docker and ROS commands in Ubuntu. Keep the checkout in the Ubuntu
  filesystem. Foxglove Desktop runs on Windows and connects through
  [WSL 2 localhost forwarding](https://learn.microsoft.com/windows/wsl/networking).
  This workflow still needs an end-to-end test.

#### macOS

Install one container runtime on your Mac. Both options provide Docker Compose
and Buildx. Use CPU services on macOS.

- **OrbStack** (recommended). Install and open [OrbStack](https://orbstack.dev/download).
  If your terminal is using a different Docker context, run
  `docker context use orbstack`. The bridge is reachable on macOS at
  `localhost` with [OrbStack host networking](https://docs.orbstack.dev/docker/network).
- **Docker Desktop**. Install and open [Docker Desktop](https://docs.docker.com/get-docker/desktop/)
  4.34 or later. Under **Settings → Resources → Network**, enable
  [host networking](https://docs.docker.com/engine/network/drivers/host/) and
  select **Apply and restart**. Enhanced Container Isolation must be disabled.
  If your terminal is using a different Docker context, run
  `docker context use desktop-linux`.

#### Start the Compose service

Run from the AP1 repo root. Replace `YOUR_SERVICE` with a Compose service
from your subsystem's Docker instructions.

```bash
docker context show
test -f .env || cp .env.example .env
service=YOUR_SERVICE
docker compose up -d "$service"
docker compose ps "$service"
```

Confirm that the context matches your runtime and the service is running.
If you need a local image, follow the build steps for your service in the
[AP1 Docker guide](../docker/README.md#everyday-use), then rerun
`docker compose up -d "$service"`. For a dev service, build the workspace and
launch the nodes as described in the subsystem's instructions.

### Native ROS 2

Follow the [AP1 native setup](../SETUP.md) on Ubuntu (including Ubuntu on WSL 2)
and launch your subsystem. Use a second terminal in the same ROS environment
for the bridge.

## 2. Launch Foxglove Bridge

For **Docker**, `ros-jazzy-foxglove-bridge` is already pre-installed in the AP1
Docker images (`docker/base.Dockerfile`). Open a shell in your running service
from the repo root (in the same terminal where you set `service`) and source the
AP1 ROS environment:

```bash
docker compose exec "$service" bash
source /usr/local/share/ap1/ap1_env.sh
```

For **native ROS 2** on Ubuntu, install the bridge package once if it is not
already present, then source ROS 2 and your built AP1 workspace:

```bash
sudo apt update
sudo apt install ros-jazzy-foxglove-bridge
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

In the ROS shell you just set up, check that you can see the nodes and topics
you expect, then start the bridge.

```bash
ros2 node list
ros2 topic list
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

If nodes are missing, confirm they are running and that the bridge and nodes
use the same `ROS_DOMAIN_ID`, compatible ROS middleware settings, and a network
and discovery configuration that lets them see each other. See
[AP1 ROS networking](../docker/README.md#networking-and-users).

Leave the terminal running once the bridge reports that it is listening on
port `8765`. See [Foxglove's ROS 2 setup guide](https://docs.foxglove.dev/docs/getting-started/frameworks/ros2).

## 3. Open the Topic Graph

1. In Foxglove Desktop, select **Open connection → Foxglove WebSocket**.
2. Enter `ws://127.0.0.1:8765` and connect.
3. Select **Add panel → Topic Graph**. Look for your subsystem's nodes and
   their publisher and subscriber arrows. See the [Topic Graph panel docs](https://docs.foxglove.dev/docs/visualization/panels/topic-graph).
4. In the graph toolbar, open the topic visibility menu and select
   **Subscribed topics**. To show only topics with both a publisher and a
   subscriber, select **Connected topics**.

Use **Orientation** and **Zoom fit** to arrange the view. You can drag individual
items to clear overlaps during a session. Manually dragged positions did not
persist when reopening the saved layout in the tested setup.

To end the session, press **Ctrl+C** in the bridge terminal. If using Docker,
exit the container shell and run `docker compose stop "$service"` from the same
host shell if you also want to stop the service.

## 4. Planning & Control (PnC) Visualization

The repository ships a ready-to-import Foxglove layout for the Planning &
Control stack at [`docs/foxglove_pnc_layout.json`](foxglove_pnc_layout.json).

### Import the PnC layout

1. Connect Foxglove Desktop to `ws://127.0.0.1:8765`.
2. Open the **Layouts** menu in the top-right toolbar and choose
   **Import from file...**.
3. Select `docs/foxglove_pnc_layout.json` from your local checkout.

The layout opens with:

- **3D scene** (`map` fixed frame, TF enabled) displaying static Lanelet2 map
  geometry and live planning/control overlays.
- **Image** showing the PlanT2 bird's-eye-view (BEV) debug render.
- **Plot** comparing ego speed (`/ap1/actuation/speed.value`) against commanded
  target speed, acceleration, and steering angle.
- **Tabbed Inspector** with Raw Messages views for planning diagnostics, control
  diagnostics, and control commands, plus the **Topic Graph**.

### PnC visualization & diagnostic topics

| Topic | Type | Frame / Rate | Contents |
| :--- | :--- | :--- | :--- |
| `/ap1/planning/map_markers` | `visualization_msgs/MarkerArray` | `map` (`TransientLocal`) | Static Lanelet2 lane boundaries, stop lines, and passenger stops published once by `planning_viz_node`. |
| `/ap1/planning/markers` | `visualization_msgs/MarkerArray` | Native (`map`, `odom`, `base_link`), 10 Hz | Dynamic global route, PlanT2 candidate path & waypoints, speed-colored `odom` trajectory, localized objects, and steering arc preview (published only when subscribed). |
| `/ap1/planning/debug_bev` | `sensor_msgs/Image` | — | PlanT2 BEV raster debug visualization. |
| `/ap1/planning/diagnostics` | `diagnostic_msgs/DiagnosticArray` | — | Trajectory planner status, active fallback tier, and latency/freshness diagnostics. |
| `/ap1/control/diagnostics` | `diagnostic_msgs/DiagnosticArray` | — | Controller mode (`DISENGAGED`/`DRIVE`/`HOLD_STOP`/`ESTOP`), cross-track error, speed error, and fault status. |
| `/ap1/control/command` | `ap1_msgs/ControlCommand` | `base_link`, 50 Hz | Atomic steering angle (`rad`), steering rate (`rad/s`), target speed (`m/s`), target acceleration (`m/s²`), and safety `mode`. |

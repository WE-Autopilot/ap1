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

## 2. Install and launch Foxglove Bridge

For **Docker**, run these commands from the repo root in the same terminal where
you set `service`. The package is installed as root, and the bridge runs as the
container's regular user.

```bash
docker compose exec --user root "$service" bash -c 'apt-get update && apt-get install -y ros-jazzy-foxglove-bridge'
docker compose exec "$service" bash
```

Inside the container shell, source the AP1 ROS environment.

```bash
source /usr/local/share/ap1/ap1_env.sh
```

For **native ROS 2**, run these commands from the root of your built AP1
workspace on Ubuntu.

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
port `8765`. For Docker, repeat the package install if Compose recreates the
bridge container. See [Foxglove's ROS 2 setup guide](https://docs.foxglove.dev/docs/getting-started/frameworks/ros2).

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

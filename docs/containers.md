# AP1 Containers: Dev, Test, and Prod

AP1 defines two sets of Compose services in `modules/`:

- **Deploy services** (`modules/docker-compose.yaml`): prebuilt images that auto-launch ROS nodes on startup (`restart: unless-stopped`). Used on the car and for testing built images.
- **Dev services** (`modules/docker-compose.dev.yaml`): idle shell containers (`sleep infinity`, `restart: "no"`) with your host repo mounted into `/ws/src`. Used for writing code, building, and launching nodes manually.

For Docker install, WSL/macOS notes, and `docker buildx bake` targets, see [docker/README.md](../docker/README.md).

## Dev vs. Test vs. Prod

| Mode | Service / Command | Config & Assets |
| :--- | :--- | :--- |
| **Dev** | `perception-dev-cpu`, `control-dev`, `planning-dev`, `all-dev-cpu` (and `-gpu`) | Passed per command (`model_path:=`, `map_bundle_dir:=`, `--params-file`) |
| **Test** | `colcon test`, `pytest`, `docker compose run --rm`, or `scripts/run_*_sim.sh` | Checked-in fixtures (`test/`, `simulation/maps/`) |
| **Prod** | `perception-gpu`, `control`, `planning-gpu`, or `--profile all-deploy` | Host `.env` on the car (`AP1_MAP_BUNDLE_DIR`, `AP1_CONTROL_PROFILE`, etc.) |

Running `docker compose up planning-cpu` without setting `AP1_MAP_BUNDLE_DIR` will crash-loop because `planning-cpu` is a deploy service and `/opt/ap1/maps/default` does not exist. Use `planning-dev` or `all-dev-cpu` for local development.

## Dev

Stop deploy services first so you do not run duplicate ROS nodes, then start a dev shell:

```bash
docker compose --profile '*' down
docker compose up -d all-dev-cpu        # or perception-dev-cpu, control-dev, planning-dev
docker compose exec all-dev-cpu bash
```

Build and source from `/ws` (colcon output persists in named volumes):

```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
```

Launch nodes manually with whatever config, model, or map you need:

```bash
# Perception
ros2 launch ap1_perception yolo.launch.py model_path:=/ws/src/perception/models/yolo26n.onnx

# Control
ros2 run ap1_control control_node --ros-args --params-file /ws/src/control/config/control_kart.yaml

# Planning
ros2 launch ap1_planning planning.launch.py \
  map_bundle_dir:=/ws/src/planning/test/fixtures/test_routing_map_bundle \
  proposer_mode:=mock
```

`planning-dev` and `all-dev-*` also mount `simulation/` and `scripts/` at `/ws/simulation` and `/ws/scripts`.

## Test

- **Package unit tests** (inside a dev container after `colcon build`):
  ```bash
  colcon test --packages-select ap1_planning   # or ap1_perception, ap1_control, ap1_msgs
  colcon test-result --verbose
  ```
- **Pure-Python simulation tests** (host or container):
  ```bash
  python3 -m pytest simulation/tests -v
  ```
- **Deploy-image tests** (use `run --rm`, not `exec`, so the entrypoint sources ROS):
  ```bash
  docker compose run --rm perception-cpu pytest /opt/ap1/share/ap1_perception/test/deploy
  ```
- **Closed-loop simulation** (inside `planning-dev` or `all-dev-cpu`):
  ```bash
  /ws/scripts/run_kinematic_sim.sh --mode mock --suite all
  ```

## Prod

Set vehicle-specific paths and ROS discovery in the gitignored root `.env` (copied from `.env.example`):

```dotenv
COMPOSE_FILE=modules/docker-compose.yaml:modules/docker-compose.dev.yaml
ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
AP1_CONTROL_PROFILE=kart
AP1_PLANNING_MAPS_DIR=/opt/ap1/maps
AP1_MAP_BUNDLE_DIR=/opt/ap1/maps/campus_v1
AP1_PROPOSER_MODE=onnx
```

Start the vehicle stack from one GPU image:

```bash
docker compose --profile all-deploy up -d
docker compose logs -f all-planning
```

Do not run standalone deploy services (`perception-gpu`, `control`, `planning-gpu`) alongside `--profile all-deploy`. To test a single deploy container locally without editing `.env`, pass overrides inline:

```bash
AP1_PLANNING_MAPS_DIR=../src/planning/test/fixtures \
AP1_MAP_BUNDLE_DIR=/opt/ap1/maps/test_routing_map_bundle \
docker compose up -d planning-cpu
```

## Environment Variables

| Variable | Default | Used by | Purpose |
| :--- | :--- | :--- | :--- |
| `AP1_REGISTRY` | `ghcr.io/we-autopilot/ap1` | All | Image registry prefix |
| `AP1_TAG_SUFFIX` | *(empty)* | Deploy | Optional `-<git-sha>` tag pin |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | `LOCALHOST` | All | `LOCALHOST` locally, `SUBNET` on the car |
| `AP1_CONTROL_PROFILE` | `kart` | `control`, `all-control` | Selects `control_kart.yaml` or `control_carla.yaml` |
| `AP1_PLANNING_MODELS_DIR` | `../src/planning/models` | `planning-*`, `all-planning` | Host directory mounted at `/opt/ap1/models` |
| `AP1_PLANNING_MAPS_DIR` | `../src/planning/maps` | `planning-*`, `all-planning` | Host directory mounted at `/opt/ap1/maps` |
| `AP1_MAP_BUNDLE_DIR` | `/opt/ap1/maps/default` | `planning-*`, `all-planning` | Map bundle passed to `planning.launch.py` |
| `AP1_PROPOSER_MODE` | `mock` (CPU) / `onnx` (GPU) | `planning-*`, `all-planning` | PlanT 2.0 backend |

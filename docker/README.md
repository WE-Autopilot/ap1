# AP1 Docker

Containerized build and dev environment for AP1 modules, modelled on
[WATonomous' wato_monorepo](https://github.com/WATonomous/wato_monorepo).
Modules with Docker services are defined in `modules/`. Use `ap1_setup.sh` for native setup.

Perception images come in two variants built from the same files:

| Variant | Base image | onnxruntime | For |
|---|---|---|---|
| `cpu` | `ubuntu:24.04` | `onnxruntime` | anyone, no GPU needed (image ~2.9 GB) |
| `gpu` | `nvidia/cuda:13.0.3-cudnn-runtime-ubuntu24.04` | `onnxruntime-gpu` | NVIDIA GPU machines (image ~8.3 GB) |

Both variants run the same perception code with different dependencies. The
YOLO node's `device` parameter selects the hardware. See
[Control and planning](#control-and-planning), [Localization](#localization) and [Mapping](#mapping) for the CPU-only services.

## Setup

1. Docker with Buildx and Compose (2.24 or newer).
   - Arch: `sudo pacman -S docker docker-buildx docker-compose`
   - Ubuntu: [Docker's apt repo](https://docs.docker.com/engine/install/ubuntu/)
     (includes `docker-buildx-plugin` and `docker-compose-plugin`)
   - Windows: use WSL 2 and follow the Ubuntu steps inside it. See
     [Windows (WSL 2)](#windows-wsl-2) first.
   - macOS: [Docker Desktop](https://docs.docker.com/desktop/setup/install/mac-install/)
     (includes Buildx and Compose). See [macOS](#macos) for what works.
   - Linux and WSL: add yourself to the `docker` group, then log out and back in.
2. GPU machines only (Linux and WSL): NVIDIA driver 580 or newer (needed for CUDA 13) and the
   [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html),
   then `sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker`.
3. For perception, install [Git LFS](https://git-lfs.com), then `git lfs pull` in the repo. Models live in
   `src/perception/models/` (LFS) and the folder is mounted read-only at
   `/opt/ap1/models`, so a model can be swapped without rebuilding. If
   `yolo26n.onnx` is a small text pointer instead of ~10 MB, run `git lfs pull`.
4. From the repo root, copy the Compose settings template if you do not have
   a local `.env` yet:

   ```bash
   test -f .env || cp .env.example .env
   ```

   An existing `.env` should contain
   `COMPOSE_FILE=modules/docker-compose.yaml:modules/docker-compose.dev.yaml`.
   Run Compose commands from the repo root. Run ROS and colcon commands from
   the container shell. The template lists optional image and ROS settings.

### Windows (WSL 2)

Run everything, including the repo and Docker, inside an Ubuntu WSL distro. It
then behaves like an Ubuntu machine.

1. (if you do not have an Ubuntu 24.04 install) In an admin PowerShell: `wsl --install -d Ubuntu-24.04`,
   reboot, and open Ubuntu from the Start menu.
2. Clone the repo inside WSL (e.g. `~/code/ap1`), not under `/mnt/c`.
3. Install Docker Engine inside WSL with the Ubuntu steps above. It needs
   systemd, which new WSL installs turn on. Check that `/etc/wsl.conf` contains
   ```ini
   [boot]
   systemd=true
   ```
   If not, add it and run `wsl --shutdown` in PowerShell.

   Prefer this over Docker Desktop: Docker Desktop's engine runs outside your
   Ubuntu distro, so `network_mode: host` and `ipc: host` don't connect containers
   to native ROS nodes in WSL the way they do on Linux. If Docker Desktop is
   installed, turn off its WSL integration for this distro (Settings > Resources >
   WSL Integration) so `docker` uses the engine inside WSL.
4. GPU: install the NVIDIA driver (580 or newer) on Windows only. WSL uses it
   automatically, so never install a Linux NVIDIA driver inside WSL. Then
   install the NVIDIA Container Toolkit inside WSL (setup step 2). `nvidia-smi`
   in WSL should list your GPU.
5. Talking to other machines (`ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, see below):
   WSL's default NAT networking keeps ROS discovery off your LAN. Switch to
   mirrored networking (Windows 11 22H2 or newer) by putting this in
   `%UserProfile%\.wslconfig` and running `wsl --shutdown`:
   ```ini
   [wsl2]
   networkingMode=mirrored
   ```
   Windows Firewall may also need to allow the traffic.

### macOS

Docker Desktop runs containers in a Linux VM, on both Intel and Apple Silicon
(Apple Silicon builds arm64 images natively).

- Every command below works with the CPU variant (`-cpu` targets and services).
  There's no GPU variant on macOS: `-gpu` services and `device:=cuda` need an
  NVIDIA GPU.
- Keep the repo under your home folder. Docker Desktop shares `/Users` with
  containers by default.
- Host networking means the VM's network, not your Mac's. Containers reach each
  other fine (dev containers, tests), but ROS discovery doesn't reach
  other machines, so `SUBNET` won't find the car or teammates. Use a Linux
  machine for that.

## Everyday use

Images are built with `docker buildx bake` and run with `docker compose` from
the repo root (your `.env` file from [Setup](#setup) step 4 points
`docker compose` at `modules/`, and service names match the `bake` targets):

```bash
docker buildx bake -f docker/docker-bake.hcl --load perception-dev-cpu
docker compose up -d perception-dev-cpu
docker compose exec perception-dev-cpu bash
```

Inside the container, `src/msgs` and `src/perception` from your checkout are
mounted at `/ws/src`, so edits on the host show up immediately. The dev image
has no prebuilt copy of them: build both in the container, from `/ws`:

```bash
cd /ws
colcon build --symlink-install     # builds into /ws/install (kept across restarts)
source install/setup.bash
```

Always run `colcon build` from `/ws`. Run from a package folder like
`/ws/src/perception`, it writes `build/`, `install/` and `log/` into your
checkout on the host, and later builds from `/ws` then find the package twice.

Try launching the YOLO node from the `ap1_perception` ROS package:

```bash
ros2 launch ap1_perception yolo.launch.py
```

In the dev container the node loads the model installed with the package from
your mounted source, and logs the path at startup. Pass
`model_path:=/path/to/model.onnx` to try another one; the deploy services pass
the mounted `/opt/ap1/models/yolo26n.onnx`.

The deploy image runs the YOLO node on its own.
In another terminal, try:

```bash
docker buildx bake -f docker/docker-bake.hcl --load perception-cpu # build the perception cpu image
docker compose up -d perception-cpu        # start the perception cpu service, which starts the YOLO node
docker compose logs -f perception-cpu      # follow its logs
docker compose --profile '*' down          # stop all AP1 containers (keeps dev build volumes)
```

After changing code or Dockerfiles, rebuild with bake,
then `docker compose up -d` will recreate the container from the new
image. If an image isn't built locally, compose pulls it from the registry.

### Tests

Tests live in each package's `test/` folder and run with `colcon test`.
`test/deploy/` holds the subset that also ships in the deploy image, to check
the exact image that runs on the car:

- `test_perception_environment.py`: dependencies import and work together
  (cv_bridge with apt's numpy, CUDA onnxruntime on GPU images), YOLO inference.
- `test_yolo_node.py`: launches `yolo_node`, feeds it a stop-sign photo with
  camera info and a point cloud over ROS, and checks the published entity. The
  photo is downloaded to a temporary folder and deleted once loaded, so this
  test needs internet.

The other tests in `test/` are unit tests that only run in dev containers.

The tests launch their own nodes in a ROS domain no other test run uses, so
they never talk to running containers or to a teammate's nodes. They run on
the GPU when the image is a GPU image and a GPU is visible, and on CPU otherwise.

In a dev container, from `/ws` after `colcon build`:

```bash
colcon test --packages-select ap1_perception
colcon test-result --verbose
```

Against a deploy image, through the deploy service so the model is mounted:

```bash
docker compose run --rm perception-cpu pytest /opt/ap1/share/ap1_perception/test/deploy
```

Use `docker compose run`, not `exec`: `exec` skips the image's entrypoint, so ROS
isn't sourced. The same commands work in the all-modules containers
(`all-dev-cpu` and `all-dev-gpu`, `all-perception`).

### GPU

For the GPU variant, use the `-gpu` targets and service names (`perception-gpu`,
`perception-dev-gpu`) in place of `-cpu`:

```bash
docker buildx bake -f docker/docker-bake.hcl --load perception-dev-gpu
docker compose up -d perception-dev-gpu
docker compose exec perception-dev-gpu bash
```

The GPU image sets `AP1_GPU=1`, which makes `yolo.launch.py` default to
`device:=cuda` (failing at startup if the GPU isn't usable, rather than silently
running on CPU). `device:=auto` uses the GPU when available.

### Control and planning

Both modules have CPU deploy and dev images. Each node loads one ROS parameter
file at startup:

| Service | ROS node | Parameter file |
|---|---|---|
| `control` | `/ap1_control` | `src/control/config/control.yaml` |
| `planning` | `/ap1_planning` | `src/planning/config/planner.yaml` |

Control's file contains the controller settings. Planning's file contains the
topics, debug setting, and ordered state-machine transitions.

Build and launch the deploy services from the repo root:

```bash
docker buildx bake -f docker/docker-bake.hcl --load control planning
docker compose up -d control planning
docker compose logs -f control planning
```

Deploy services load their parameter files from
`/opt/ap1/share/<package>/config/` inside the image. Rebuild the corresponding
image after editing its YAML. Both nodes log when initialized. They report
missing inputs while upstream ROS topics are idle.

Both dev services start idle, mount their module and shared message sources,
and keep colcon output in named volumes. Start the containers from the repo
root:

```bash
docker buildx bake -f docker/docker-bake.hcl --load control-dev planning-dev
docker compose up -d control-dev planning-dev
```

Open a ROS shell with `docker compose exec control-dev bash` or
`docker compose exec planning-dev bash`. Build and source the workspace in
each shell:

```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
```

Before starting a dev node, stop any running deploy instance for that module
from the host. Run the corresponding command in the dev shell to start the
node and see its logs there:

```bash
# In control-dev
ros2 run ap1_control control_node --ros-args --params-file /ws/src/control/config/control.yaml

# In planning-dev
ros2 run ap1_planning planner_node --ros-args --params-file /ws/src/planning/config/planner.yaml
```

Press Ctrl+C to stop the foreground node. From the host, use
`docker compose stop control-dev planning-dev` to stop the dev containers.

### Localization

CPU deploy and dev images, like control and planning. Its dependencies (PCL,
`pcl_ros`, Autoware's NDT scan matcher and map loaders) are apt packages that
rosdep installs from `src/localization/package.xml`.

The `localization` service runs `object_relay_node` (perception objects to
P&C), localization's only working node so far: `localization_node` is a stub
until the localization launch file lands, which then becomes the service's
command.

```bash
docker buildx bake -f docker/docker-bake.hcl --load localization-dev
docker compose up -d localization-dev
docker compose exec localization-dev bash
```

Build and run inside as for control (`colcon build` from `/ws`). Localization
is in both all-modules images.

### Foxglove

Every image includes `foxglove_bridge` (installed in `base.Dockerfile`), which
the Foxglove app connects to for viewing ROS topics and publishing commands. It
replaces the console. With host networking, one bridge sees every container's
topics, and only one can run per machine (they'd share port 8765).

- **Dev:** run it in any dev container, after building `ap1_msgs` there so it
  can serve AP1's message types:
  `ros2 launch foxglove_bridge foxglove_bridge_launch.xml`
- **Car:** the `all-deploy` profile includes `all-foxglove`, which runs the
  bridge from the `all` image.

In the app: Open connection → Foxglove WebSocket → `ws://127.0.0.1:8765` (or the
car's address). On macOS, turn on Docker Desktop's host networking first
(Settings → Resources → Network; needs a signed-in Docker account), or the app
can't reach the port.

### Mapping

Mapping runs offline (never on the car), so it isn't in the all-modules images
and its deploy service starts nothing by itself. LIO-SAM is built into every
mapping image (`/opt/ap1`, from WE-Autopilot's fork, see
`docker/mapping.Dockerfile`), so there's nothing to clone, patch or build for it.
Recordings come from the repo's `bags/` (`/ws/bags`) and maps are written to its
`maps/` (`/ws/maps`).

| Service | Image | For |
|---|---|---|
| `mapping` | `mapping:cpu` | one-off runs, e.g. mapping a bag; what CI tests |
| `mapping-dev` | `mapping:cpu-dev` | working on `ap1_mapping` |
| `mapping-dev-amd64` | `mapping:amd64-dev` | CARLA recording: the CARLA client only exists for x86_64 (runs under Rosetta on Apple Silicon) |

Map a bag with the deploy image:

```bash
docker buildx bake -f docker/docker-bake.hcl --load mapping
docker compose run --rm mapping ros2 run ap1_mapping map_bag --bag kart/<name>
```

Dev container for mapping only (`all-dev-cpu` has mapping too, see [All modules](#all-modules)):

```bash
docker buildx bake -f docker/docker-bake.hcl --load mapping-dev
docker compose up -d mapping-dev
docker compose exec mapping-dev bash
```

In that shell, build `ap1_msgs` and `ap1_mapping` (LIO-SAM is already in the
image), then use the tools:

```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
ros2 run ap1_mapping map_bag --bag carla/<name>_filtered
```

To record from CARLA, use `mapping-dev-amd64` the same way, with `CARLA_HOST`
set in your shell or `.env`. It has its own build volumes, so the two dev
containers never overwrite each other's builds:

```bash
docker buildx bake -f docker/docker-bake.hcl --load mapping-dev-amd64
docker compose up -d mapping-dev-amd64
docker compose exec mapping-dev-amd64 bash
```

Then `ros2 run ap1_mapping map_carla --map Town01 --short` (after the same
`colcon build`) records into `bags/carla/` and maps the result.

### All modules

The `all` images bundle the containerized modules from the same commit with one
shared build of `ap1_msgs`.

For development, `all-dev-cpu` and `all-dev-gpu` are single containers with the
module sources and shared messages mounted at `/ws/src`. They also include
mapping (with LIO-SAM prebuilt) and mount `maps/`; `all-deploy` doesn't, since
mapping never runs on the car. The repo's `.devcontainer/devcontainer.json`
opens `all-dev-cpu`, building its image first.
Build and run everything from one shell:

```bash
docker buildx bake -f docker/docker-bake.hcl --load all-dev-cpu
docker compose up -d all-dev-cpu
docker compose exec all-dev-cpu bash
```

Inside, `colcon build` from `/ws` builds the mounted packages. Source
`install/setup.bash` to use them with `ros2`.

For deployment, `all-deploy` is a GPU image (`ap1/all:gpu`), like the car. The
`all-deploy` profile runs one container per module with the same commands and
mounts as the standalone services. Each restarts and logs on its own:

```bash
docker buildx bake -f docker/docker-bake.hcl --load all-deploy
docker compose --profile all-deploy up -d
docker compose logs -f all-perception
```

Stop standalone deploy services for the same modules before starting
`all-deploy` to avoid duplicate ROS nodes.

### Settings

Compose reads these from your shell or from your `.env` file. Bake reads only
from your shell, so set `AP1_REGISTRY` there if you change it. All are optional:

| Variable | Default | What it sets |
|---|---|---|
| `AP1_REGISTRY` | `ghcr.io/we-autopilot/ap1` | image name prefix |
| `AP1_TAG_SUFFIX` | empty | appended to the deploy image tag, e.g. `-<git sha>` to run an exact CI-built image |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | `LOCALHOST` | how far ROS discovery reaches |
| `ROS_DOMAIN_ID` | `0` | ROS domain. Must match any native nodes you talk to |

### Networking and users

Containers use host networking and IPC, so they talk to ROS nodes on the host
and in other containers as long as `ROS_DOMAIN_ID` (and `RMW_IMPLEMENTATION`,
if you set one) match. Recordings in `bags/` appear at `/ws/bags`.

ROS discovery stays on your machine by default (the compose file defaults
`ROS_AUTOMATIC_DISCOVERY_RANGE` to `LOCALHOST`), so people developing on the
same network, like campus Wi-Fi, never see each other's topics. To talk to another
machine (the car, a teammate's laptop), run `export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`
on both before starting, and use the same `ROS_DOMAIN_ID`. The value is
case-sensitive, and ROS silently falls back to localhost-only on an invalid one
(e.g. `subnet`). For native (non-Docker) work on shared networks, put
`export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` in your shell rc too.

Both `deploy` and `develop` containers run as Ubuntu 24.04's built-in `ubuntu`
user (`1000:1000`), so files created in mounted folders belong to the standard
Linux host user (`1000:1000`) and Fast DDS shared memory works across containers
and host tools. If you previously ran containers as root, remove their leftover
shared-memory files once with
`sudo rm /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*` while no ROS nodes are running.

## Adding a dependency

1. Declare it in the module's `package.xml` (e.g. `src/perception/package.xml`) with its
   [rosdep key](https://github.com/ros/rosdistro/tree/master/rosdep). Prefer apt
   keys (`python3-...`). Keys ending in `-pip` install from PyPI.
2. Pin any pip package in `config/pip-constraints.txt`. rosdep can't pin
   versions, so this file is what keeps builds reproducible.
3. Something rosdep can't express at all goes in the `dependencies` stage of
   `<module>.Dockerfile`. This is a last resort. Install it with `RUN`; don't
   `COPY` files from the repo there (see [How the build works](#how-the-build-works)).

If a dependency differs between CPU and GPU, use a condition on `AP1_GPU`, like
the onnxruntime entries in `package.xml`.

Never pip-install `numpy`: ROS's `cv_bridge` is built against Ubuntu's numpy
(1.26). The constraints file blocks upgrades, and the deploy tests check it.

## Layout

```
.env.example                  template for local Compose settings (Setup step 4)
.dockerignore                 keeps bags and build output out of images
bags/                         recordings, mounted at /ws/bags (contents gitignored)
maps/                         mapping output, mounted at /ws/maps (contents gitignored)
modules/                      how modules run and which hardware variants they support
  docker-compose.yaml         deploy services: mounts, networking, launch commands
  docker-compose.dev.yaml     dev services: extend deploy and mount source
docker/                       how images are built
  base.Dockerfile             ROS Jazzy base, plus the shared pipeline:
                              rosdep scan -> install -> build -> deploy/develop
  <module>.Dockerfile         module sources and extra dependencies
  all.Dockerfile              merges every module's sources for the all-modules images
  docker-bake.hcl             build graph: variants x targets (used locally and by CI)
  config/                     entrypoint, shell env, pip version pins, pyproject mask
```

## How the build works

`docker-bake.hcl` chains two Dockerfiles per variant:

1. The `base` stage of `base.Dockerfile` installs ROS on the variant's
   starting image. It's rebuilt only when its instructions change.
2. `perception.Dockerfile` defines `source` (`src/msgs` + `src/perception`)
   and `dependencies` (the base plus anything rosdep can't express).
3. The remaining stages of `base.Dockerfile` take those two stages, which bake
   passes in as the named contexts `module-source` and `module-deps`:
   - `rosdep_scan` resolves every `package.xml` into apt and pip package lists.
   - `dependencies` installs the lists. Docker caches this layer until the
     lists change, so editing code never reinstalls packages.
   - `build` runs `colcon build` into `/opt/ap1`.
   - `deploy` copies only `/opt/ap1` on top of the dependencies, with no sources
     or build tree. This image runs on the car.
   - `develop` is `dependencies` plus dev tools, with no prebuilt workspace:
     you build the mounted source in `/ws`.

Only `source` stages may `COPY` from the repo. The `base` stage and the module
`dependencies` stages are passed between bake targets as contexts, and a
`COPY` from the build context in one of them breaks the cache of everything
built on it: every CI build would reinstall all packages. That's why the
entrypoint and shell setup are copied in `base.Dockerfile`'s `dependencies`
stage, after the install.

Dev build output lives in named volumes, one set per variant
(`ap1_perception-build-cpu`, `...-gpu`, and the same for `install` and `log`),
so CPU and GPU dev containers never reuse a build compiled against the other
image. Control, planning and localization each have one set (e.g. `ap1_planning-build`), and the all-modules
dev containers one per variant (`ap1_all-build-cpu`, ...).
`docker compose --profile '*' down` keeps them; delete them with
`docker volume rm` to start clean.

Deploy containers restart after a crash or reboot until stopped with
`docker compose --profile '*' down`. Dev containers don't.

BuildKit only builds the stages a target needs, so building `base-<variant>`
(target `base`) never touches the module stages, and the module targets
(`deploy`, `develop`) start from the module contexts instead of `base`.

The all-modules images go through the same pipeline, with the module stages
combined first:

- `all-source-<variant>` (`all.Dockerfile`) copies every module's `source`
  stage into one tree, so `rosdep_scan` and `build` see all packages.
- `all-deps-<variant>` stacks the modules' `dependencies` stages: each module's
  stage is built with the previous module's as its `base`. They can't be merged
  with `COPY` like sources, since a `dependencies` stage can install packages.

Both are built per variant, so `rosdep_scan` resolves the `AP1_GPU` conditions in
`package.xml` for the right image.

New modules add a `<module>.Dockerfile`, targets in `docker-bake.hcl`, and a
service in each `modules/` compose file. They reuse `base.Dockerfile` as is. To
include a module in the all-modules images, also add a `COPY` line in
`all.Dockerfile`, its `source` target to `all-source`'s contexts, a step to the
`all-deps` stack, an `all-<module>` deploy service, and its source mount in the
`all-dev-*` services.

## CI

Module image workflows build and test deploy images on PRs that touch their
module, `docker/`, or `src/msgs/`:

- `.github/workflows/perception-images.yml` builds both perception variants
  and runs the deploy tests in each. The runners have no GPU, so the GPU
  image's inference runs on CPU there; CI only checks that its onnxruntime has
  CUDA support.
- `.github/workflows/control-images.yml` builds the control image and checks
  that `control_node` starts with its installed config and stays up.
- `.github/workflows/planning-images.yml` builds the planning image and checks
  that `planner_node` starts with its installed parameter file and stays up.
- `.github/workflows/localization-images.yml` builds the localization image and
  checks that `object_relay_node` starts and stays up.

On `main` they push module images to `ghcr.io/we-autopilot/ap1/<module>`
with a per-commit tag alongside the regular tag. They also run on pushes to `development`, without pushing
images, so PRs into `development` start from a warm build cache.

Each image uses its own GitHub Actions cache scope. See `cache_from` and
`cache_to` in `docker-bake.hcl`. A PR can read its own cache and its base
branch's. A
build only reinstalls packages when a `package.xml` or `pip-constraints.txt`
changes, as long as the rule in [How the build works](#how-the-build-works)
holds. The all-modules images aren't built in CI.

## Not covered yet

- **UFLD node.** It needs torch, which isn't in the image. Only the YOLO node
  is supported.
- **Live RealSense camera.** The container has no USB device access yet. Replay
  bags instead (see `SETUP.md` section 7; run it inside the dev container).
- **Jetson / arm64 images.** These would be a new entry in `VARIANTS` in
  `docker-bake.hcl` once the Orin's JetPack version is settled.

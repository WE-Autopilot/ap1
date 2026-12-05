# AP1 | 2025-6

This is WE Autopilot's master workspace for development of the self-driving car system called AP1.

## Setup

Docker only: see [docker/README.md](docker/README.md). Images are built with `docker buildx bake` and run with `docker compose`; the dev containers (`.devcontainer/`) have every module's dependencies, LIO-SAM included.

## Repo Structure

```text
docker/            Dockerfiles, bake file, and their configs
modules/           Docker Compose files: how module containers run
scripts/           Smoke tests and utilities (see scripts/README.md)
tools/             Offline tools (osm_parser/)
src/
  bringup/         ap1_bringup: launch files to run the whole stack in a dev container
  msgs/            ap1_msgs: messages between subsystems
  perception/      ap1_perception
  mapping/         ap1_mapping       (Mapping & Localization; also CARLA recording and map
                                      generation tools: ros2 run ap1_mapping <tool>)
  localization/    ap1_localization  (Mapping & Localization)
  planning/        ap1_planning      (Planning & Control)
  control/         ap1_control       (Planning & Control)
```
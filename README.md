# AP1 | 2025-6

This is WE Autopilot's master workspace for development of the self-driving car system called AP1.

For setup see SETUP.md.

## Repo Structure

- `src/bringup`: launch files for the full system
- `src/msgs`: `ap1_msgs`, messages between subsystems
- `src/perception`: Perception
- `src/mapping`, `src/localization`: Mapping & Localization (`src/mapping` also holds the CARLA simulation and map generation tools: `ros2 run ap1_mapping <tool>`)
- `src/planning`, `src/control`: Planning & Control
- `src/console`: operator console UI
- `scripts/`: helper scripts

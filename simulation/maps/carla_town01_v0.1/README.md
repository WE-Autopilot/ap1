# CARLA Town01 Map Bundle (`carla_town01_v0.1`)

`map.osm` (~1.2 MB) is intentionally excluded from git (`*.osm` in `.gitignore`).

To run CARLA or kinematic closed-loop tests, generate `map.osm` against a running CARLA `0.9.16` server:

```bash
python3 simulation/tools/build_carla_map_bundle.py
```

If you don't have access to CARLA, download the pre-generated `map.osm` from **Notion** and place it in this directory alongside `map_projector.yaml` and `map_manifest.json`:

```text
simulation/maps/carla_town01_v0.1/map.osm
```

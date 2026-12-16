# Agricultural Farm Terrain (`models/farm_terrain/`)

Procedurally generated agricultural soil ground mesh with micro-relief undulations, cultivated furrow/row ridges, and soil friction properties for mobile robot navigation.

## Files
- `model.config` — Gazebo Harmonic model metadata (`farm_terrain`).
- `model.sdf` — Static terrain visual + triangle collision geometry.
- `meshes/` — Generated OBJ/texture terrain mesh produced by [`simulation/scripts/terrain_builder.py`](../../simulation/scripts/terrain_builder.py).

## Regeneration
Do not edit `model.sdf` or `meshes/` manually. Modify terrain parameters under `terrain:` in [`simulation/config/jasmine_farm.yaml`](../../simulation/config/jasmine_farm.yaml) and run:
```bash
python3 ~/Pluckatron_ws/simulation/scripts/generate_jasmine_farm.py
```

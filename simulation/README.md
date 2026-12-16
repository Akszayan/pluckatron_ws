# Jasmine Farm Simulation (`simulation/`)

Procedural agricultural farm generation, Gazebo Harmonic worlds, ROS 2–Gazebo bridge configurations, and pre-launch automation scripts.

## Directory Layout
```text
simulation/
├── config/
│   ├── jasmine_farm.yaml            # Central YAML configuration (rows, spacing, physics, seed)
│   ├── jasmine_farm_bridge.yaml     # Farm overview/row/closeup camera & clock GZ<->ROS2 bridge
│   ├── jasmine_gz_bridge.yaml       # Standalone single-plant Gazebo bridge
│   ├── generated_farm_manifest.json # Auto-generated plant pose & metadata manifest (JSON)
│   └── generated_farm_manifest.yaml # Auto-generated plant pose & metadata manifest (YAML)
├── launch/
│   └── farm.launch.py               # Pre-launch regenerator + Gazebo Harmonic GUI + ROS 2 bridge
├── scripts/
│   ├── generate_jasmine_farm.py     # Main reproducible procedural farm world generator
│   ├── jasmine_bush_builder.py      # Compliant/breakable jasmine bush variant generator
│   ├── terrain_builder.py           # Natural irregular soil terrain mesh builder
│   ├── vegetation_builder.py        # Sparse grass, weed & boundary vegetation generator
│   ├── jasmine_farm_targets.py      # Farm-wide flower/bud pose query utility
│   └── jasmine_realtime_targets.py  # Real-time target-pose publisher
└── worlds/
    ├── jasmine_farm.sdf             # Generated full plantation Gazebo Harmonic world
    ├── jasmine_plucking_world.sdf   # Single-plant manipulation world
    ├── jasmine_showcase.sdf         # Static showcase world
    └── jasmine_wind_showcase.sdf    # Wind-swaying bush physics world
```

## Usage
Regenerate the farm from `config/jasmine_farm.yaml` and launch Gazebo UI + ROS 2 bridge:
```bash
source /opt/ros/jazzy/setup.bash && source ~/Pluckatron_ws/install/setup.bash
ros2 launch ~/Pluckatron_ws/simulation/launch/farm.launch.py
```
Or regenerate offline only:
```bash
python3 ~/Pluckatron_ws/simulation/scripts/generate_jasmine_farm.py
```
See [`docs/JASMINE_FARM_SIMULATION.md`](../docs/JASMINE_FARM_SIMULATION.md) for every YAML key and validation procedure.

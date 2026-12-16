# Pluckatron Robotics Workspace (`pluckatron_ws`)

Autonomous jasmine flower harvesting robotics workspace targeting **Ubuntu 24.04**, **ROS 2 Jazzy**, and **Gazebo Harmonic (Gazebo Sim 8)**.

## Repository Structure

```text
pluckatron_ws/
├── docs/                  # Architecture guides, hardware manuals, and validation images
├── models/                # Reusable Gazebo / URDF / MJCF simulation assets
│   ├── cameras/           # Intel RealSense D405 & D435i models & mounts
│   ├── farm_terrain/      # Procedurally generated agricultural soil terrain
│   ├── jasmine_field_plant/ # Generated multi-variant field jasmine bushes
│   ├── jasmine_plant/     # Compliant/breakable jasmine plant base model
│   ├── jsfarm_rover/      # JSFarm Rover 4WD outdoor mobile base meshes & assets
│   ├── rebot_b601_rs/     # ReBot B601-RS 6-DOF manipulator + gripper assets
│   └── vegetation/        # Sparse grass tufts, weeds, shrubs, and boundary palms
├── pluckatron_rebot/      # Standalone ReBot B601-RS tabletop plucking workbench
├── simulation/            # Procedural jasmine farm generator, worlds, bridges & launch
└── src/                   # ROS 2 packages & Gazebo Harmonic C++ plugins
```

## Quick Start

### 1. Build the ROS 2 Workspace
```bash
source /opt/ros/jazzy/setup.bash
cd ~/Pluckatron_ws
colcon build --symlink-install
source install/setup.bash
```

### 2. Regenerate & Launch the Procedural Jasmine Farm
Configure layout, row/column counts, column spacing (`plant_spacing_m: 1.72`), and plant variation in [`simulation/config/jasmine_farm.yaml`](simulation/config/jasmine_farm.yaml), then launch (automatically regenerates prior to launch):
```bash
ros2 launch simulation/launch/farm.launch.py
```

### 3. Launch JSFarm Rover in the Jasmine Farm + Arrow-Key Teleop
Terminal 1 — Gazebo UI + JSFarm Rover (`diff_drive_controller` + RealSense D435i):
```bash
source /opt/ros/jazzy/setup.bash && source ~/Pluckatron_ws/install/setup.bash
ros2 launch pluckatron_rover jsfarm_rover_farm.launch.py
```
Terminal 2 — Responsive Arrow-Key / WASD Teleoperation:
```bash
source /opt/ros/jazzy/setup.bash && source ~/Pluckatron_ws/install/setup.bash
ros2 run pluckatron_rover rover_teleop.py
```

### 4. Standalone ReBot B601-RS Bud-Plucking Bench
See [`pluckatron_rebot/README.md`](pluckatron_rebot/README.md) for the MoveIt / Gazebo / wrist-camera harvesting testbed.

## Documentation Index
- [`simulation/README.md`](simulation/README.md) — Farm generator, worlds, launch & ROS–Gazebo bridges
- [`models/README.md`](models/README.md) — Simulation models index
- [`src/README.md`](src/README.md) — ROS 2 packages & Gazebo plugin overview
- [`docs/JASMINE_FARM_SIMULATION.md`](docs/JASMINE_FARM_SIMULATION.md) — Procedural farm specification & parameters
- [`docs/ASSET_STRUCTURE.md`](docs/ASSET_STRUCTURE.md) — Workspace asset hierarchy
- [`docs/B601_Camera_Mounts_README.md`](docs/B601_Camera_Mounts_README.md) — Camera mount mechanical & TF setup
- [`docs/ReBot_B601_RS_Hardware_README.md`](docs/ReBot_B601_RS_Hardware_README.md) — ReBot B601-RS manipulator hardware manual
- [`docs/ReBotArmController_ROS2_README.md`](docs/ReBotArmController_ROS2_README.md) — ROS 2 controller interface reference

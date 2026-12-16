# Pluckatron Jasmine Agricultural Farm Simulation

Procedural, parameter-driven **Jasmine (*Jasminum sambac*) Agricultural Farm** in **Gazebo Harmonic (Gazebo Sim 8)** for **ROS 2 Jazzy** on Ubuntu 24.04.

Everything—plantation dimensions, row/plant coordinates, soil terrain ridges and pathways, plant morphology and physics variations, sparse weeds/grasses, peripheral coconut palms, and validation cameras—is automatically generated pre-launch from [`simulation/config/jasmine_farm.yaml`](../simulation/config/jasmine_farm.yaml).

---

## 1. Directory Structure

```text
Pluckatron_ws/
├── models/
│   ├── jasmine_plant/          # Intact original potted tabletop model & botanical generator
│   ├── jasmine_field_plant/    # Generated reusable field bush variants + shared bud/flower archetypes
│   ├── farm_terrain/           # Procedurally generated agricultural soil mesh + collision STL
│   ├── vegetation/             # Reusable sparse grass tufts, weeds, coconut palms & boundary shrubs
│   ├── cameras/                # RealSense D405 and D435i modules + B601-RS mounts (intact)
│   └── rebot_b601_rs/          # ReBot B601-RS arm models & meshes (intact)
│
├── simulation/
│   ├── config/
│   │   ├── jasmine_farm.yaml               # Central farm, plant, physics & terrain config
│   │   ├── jasmine_farm_bridge.yaml        # Gazebo <-> ROS 2 Jazzy bridge topics for the farm
│   │   ├── generated_farm_manifest.yaml    # Auto-generated plant pose & metadata manifest
│   │   ├── generated_farm_manifest.json    # JSON copy of generated farm manifest
│   │   └── jasmine_gz_bridge.yaml          # Intact original tabletop bridge config
│   ├── launch/
│   │   └── farm.launch.py                  # Pre-launch generator + Gazebo UI + ros_gz_bridge
│   ├── scripts/
│   │   ├── generate_jasmine_farm.py        # Main procedural farm generator
│   │   ├── jasmine_bush_builder.py         # Field-planted 0.85m jasmine bush builder
│   │   ├── terrain_builder.py              # Procedural soil heightfield & PBR texture builder
│   │   ├── vegetation_builder.py           # Sparse grass, weeds & peripheral tree builder
│   │   ├── jasmine_farm_targets.py         # Multi-plant farm bud/flower PoseArray bridge
│   │   └── jasmine_realtime_targets.py     # Intact original single-plant target bridge
│   └── worlds/
│       ├── jasmine_farm.sdf                # Auto-generated farm Gazebo world
│       └── jasmine_{showcase,wind_showcase,plucking_world}.sdf  # Intact original worlds
│
├── src/
│   ├── jasmine_gz_plugins/                 # BreakableJointSystem plugin (updated for pinch_topic & B601-RS)
│   └── rebotarm_*/                         # Intact ReBot B601-RS ROS 2 packages
│
└── docs/
    ├── JASMINE_FARM_SIMULATION.md          # This documentation
    └── images/                             # Validated 5x5 and 8x10 Gazebo UI screenshots
```

---

## 2. Pre-Launch Workflow & Usage

### Regenerate & Launch (Recommended)
```bash
source /opt/ros/jazzy/setup.bash
source /home/akszayan/Pluckatron_ws/install/setup.bash
ros2 launch /home/akszayan/Pluckatron_ws/simulation/launch/farm.launch.py
```

`farm.launch.py` automatically runs `generate_jasmine_farm.py` before starting Gazebo Harmonic UI (`gz sim -r`).

### Optional Launch Arguments
- `config:=<path>`: Use an alternate YAML file (default: `simulation/config/jasmine_farm.yaml`).
- `rows:=<N>` / `columns:=<M>` / `seed:=<S>`: Quick CLI overrides passed to the generator.
- `launch_bridge:=true|false`: Start `ros_gz_bridge` for `/clock`, `/jasmine_farm/detached_events`, `/jasmine_farm/pinch_state`, and camera topics.
- `launch_targets:=true|false`: Start `jasmine_farm_targets.py` publishing `/jasmine_farm/bud_targets` (`PoseArray`) and `/jasmine_farm/realtime_targets` (`String` JSON).
- `gz_partition:=pluckatron_jasmine_farm`: Isolated Gazebo transport partition so the Gazebo GUI never attaches to another background `gz sim server`.

### Standalone Regeneration (Without Launching Gazebo)
```bash
python3 /home/akszayan/Pluckatron_ws/simulation/scripts/generate_jasmine_farm.py
# Or override dimensions quickly:
python3 /home/akszayan/Pluckatron_ws/simulation/scripts/generate_jasmine_farm.py --rows 8 --cols 10 --seed 101
```

---

## 3. Configuration Reference (`simulation/config/jasmine_farm.yaml`)

### Top-Level
- `seed`: Integer PRNG seed for deterministic, reproducible layouts, plant morphologies, terrain noise, sparse weeds/grass, and boundary trees.

### `farm` (Plantation Geometry)
| Parameter | Default | Description |
|---|---:|---|
| `rows`, `columns` | `5`, `5` | Plantation grid dimensions (`5×5=25`, `8×10=80`, `10×15=150`). |
| `row_spacing_m` | `1.25` | Center-to-center spacing between adjacent rows (m). |
| `plant_spacing_m` | `1.25` | Center-to-center spacing between plants within a row (m). |
| `farm_length_m`, `farm_width_m` | `null` | Optional minimum cultivated bounds; `null` auto-computes from row/column count + headlands. |
| `row_orientation_deg` | `0.0` | Rotation of the entire plantation grid about Z (deg). |
| `pathway_width_m` | `0.55` | Compacted walking/rover footpath width between rows (m). |
| `headland_length_m`, `headland_width_m` | `1.80`, `1.60` | Clear turning/approach margins outside the outer crop rows/ends (m). |
| `boundary_margin_m` | `1.80` | Perimeter cultivated land & earthen bund margin beyond headlands (m). |
| `placement_offset_x_m`, `placement_offset_y_m` | `0.0`, `0.0` | Global XY translation of the farm center (m). |
| `placement_jitter_m` | `0.035` | Random +/- XY plant placement jitter for organic appearance (m). |
| `yaw_jitter_rad` | `3.14159` | Random +/- Z rotation applied per plant instance (rad). |

### `plant_defaults` & `plant_overrides` (Morphology & Stages)
| Parameter | Default | Description |
|---|---:|---|
| `height_m`, `height_variation_frac` | `0.85`, `0.09` | Target shrub height above ground collar and +/- fractional variation. |
| `canopy_width_m`, `canopy_depth_m`, `canopy_variation_frac` | `0.85`, `0.85`, `0.11` | Target shrub canopy spread (X, Y) and +/- fractional variation. |
| `branch_count`, `branch_count_variation` | `13`, `2` | Number of woody-based primary canes per bush and integer variation. |
| `branch_length_scale` | `1.0` | Multiplier on cane and lateral shoot reach. |
| `leaf_density`, `bud_density`, `flower_density` | `1.0`, `1.0`, `1.0` | Multipliers for foliage density, buds per cyme, and open bloom ratio. |
| `flower_stage` | `"harvest_ready"` | `"bud_heavy"` (~6% blooms), `"harvest_ready"` (~14% blooms), `"mixed"` (~34%), `"full_bloom"` (~62%). |
| `variant_pool_size` | `4` | Number of reusable morphological bush archetypes built in `models/jasmine_field_plant/`. |
| `plant_overrides` | `[]` | List of per-plant overrides matched by `plant_id` (e.g., `"jasmine_r02_c02"`) or `row`/`col` indices. |

### `plant_physics` (Compliance, Collisions & Detachment)
- `branch_mass_kg` (`0.068`), `branch_stiffness_nm_rad` (`0.95`), `branch_damping_nms_rad` (`0.22`), `branch_joint_limit_rad` (`0.38`): 2-DoF spring-damper parameters scaled across the 4 compliant branch sway clusters per bush.
- `enable_branch_collision` (`true`), `branch_collision_radius_m` (`0.075`): Simplified cylinder collision geometry along each branch cluster plus a `0.085 m` root collar cylinder.
- `enable_wind` (`true`): Enables `<enable_wind>` aerodynamics on swaying clusters and detachable buds/flowers.
- `physics_mode` (`"auto"` | `"all_breakable"` | `"compliant_branches"`):
  - `"auto"` enables `BreakableJointSystem` detachable buds/flowers on up to `auto_breakable_max_plants` (`5`) central interactive plants (`interactive_zone_count: 5`, `max_detachable_per_plant: 10`), while all remaining plants use compliant wind-swaying + colliding branches so large `8×10` or `10×15` farms stay responsive in Gazebo UI.
  - Set `"all_breakable"` if all plants require active detachable bud joints simultaneously.
- `detachment`: Configures `bud_break_force_n` (`1.50`), `flower_break_force_n` (`0.70`), torque/yield/impulse thresholds, `require_pinch` (`false` for standalone testing; set `true` when paired with jaw contact sensors), and individual bud/flower masses (`0.0025` / `0.0035` kg).

### `terrain` & `vegetation`
- `terrain`: `grid_resolution_m` (`0.28`), `height_variation_m` (`0.045`), `soil_roughness_m` (`0.014`), `row_ridge_height_m` (`0.036`), `pathway_depression_m` (`0.014`), `soil_base_clear_radius_m` (`0.38`), `bund_height_m` (`0.14`), friction (`0.92`), contact stiffness/damping (`1.0e7` / `1.0e3`), and reddish-brown soil / footpath RGB colors.
- `vegetation`: `grass_density_per_m2` (`0.38`), `weed_density_per_m2` (`0.15`), height bounds, `pathway_bias` (`0.72`), and `boundary_vegetation` (`tree_spacing_m`, `palm_height_m`, `shrub_density`).

### `environment`
- Physics timestep (`0.002 s`), solver iterations (`60`), field breeze (`linear_velocity`, `force_scaling`), directional morning sun & sky colors, and optional validation cameras (`overview_camera`, `row_camera`, `closeup_camera`).

---

## 4. Validated Results & Known Limitations

### Validated in Gazebo Harmonic 8.15.0 (UI Mode)
- **`5 × 5` Default Farm (`25` plants):**
  - Generated automatically in `~10.7 s`; `gz sdf -k` passed (`Valid.`).
  - All `25 / 25` jasmine plants spawned on uneven reddish-brown agricultural terrain (`8.6 m × 8.2 m` cultivated extent) with `55` sparse grass tufts, `22` small weeds, and `17` peripheral coconut palms/shrubs.
  - Verified wind-induced branch sway and `BreakableJointSystem` detachment: triggered `bud_01` detachment (`/jasmine_farm/detached_events`), confirmed bud dropped from `z = 0.8542 m` down to `z = -0.0339 m` and rested on the terrain collision mesh.
- **`8 × 10` Scaled Farm (`80` plants):**
  - Changed only `rows: 8`, `columns: 10` in `jasmine_farm.yaml`; regenerated automatically in `12.04 s`; `gz sdf -k` passed (`Valid.`).
  - Verified `80 / 80` plants spawned cleanly in Gazebo UI with `14.85 m × 11.95 m` cultivated extent, `109` sparse grass tufts, `43` weeds, and `24` boundary trees/shrubs.
- **Asset Integrity:**
  - `models/jasmine_plant/`, `models/cameras/`, `models/rebot_b601_rs/`, original tabletop worlds, and `src/rebotarm_*` packages remain intact.

### Limitations / Not Yet Validated
- **Mobile Base & Manipulator Integration:** ReBot B601-RS, RealSense D405/D435i cameras, and a mobile rover chassis have not yet been spawned inside `jasmine_farm.sdf`; wheel-over-terrain navigation and closed-loop jaw pinch-force harvesting (`require_pinch: true`) remain to be validated in the next integration phase.
- **Cluster vs. Per-Cane Sway:** Field plants group 11–15 woody canes into 4 compliant sway clusters (2-DoF each) to keep Gazebo UI responsive at 25–150 plants; individual cane-level deflection is therefore coupled per quadrant cluster.
- **Breakable Joint Sharing Across Pooled Variants:** Non-overridden interactive plants sharing the same `variant_XX_brk` model share that variant's default `/jasmine_farm/variant_XX_brk/detach/...` topic unless given a unique `plant_overrides` entry or per-plant SDF namespace wrapper.

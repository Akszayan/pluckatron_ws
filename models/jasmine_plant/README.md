# Jasmine Plant (`jasmine_plant`) — Compliant, Wind-Ready & Force-Detachable Model

Photorealistic **Jasminum sambac** (Arabian Jasmine) Gazebo Harmonic & ROS 2 model featuring:
- **Compliant wind-swaying branches** (2-DoF spring-damper root joints + `<enable_wind>true</enable_wind>`)
- **Individual force-detachable buds and flowers** (`BreakableJointSystem` C++ Gazebo plugin with minimal force/torque config)
- **Full randomization & configurability** (`config/plant_config.yaml` and CLI flags)
- **Gazebo semantic labels** (`gz-sim-label-system`) + **target/calyx/cut frames** + **attribute metadata**

## Architecture

1. **Root & Pot (`pot_link`)**: Olive nursery pot + loamy soil (`0.85 kg`, pot cylinder collision).
2. **Compliant Branches (`branch_01_link` .. `branch_NN_link`)**:
   - Connected to `pot_link` via 2 orthogonal `revolute` joints (`*_sway_x_joint`, `*_sway_y_joint`) with configurable `spring_stiffness_nm_rad` (`0.22`) and `damping_nms_rad` (`0.035`).
   - Each branch carries its own stem, lateral shoots, leaves, and **8-sepal green calyxes** (`meshes/branches/branch_XX.glb`) so calyxes stay on the stem after plucking.
3. **Detachable Pluckables (`bud_XX_link`, `flower_XX_link`)**:
   - Every bud and every flower is an independent rigid-body link (`meshes/pluckables/bud_XX.glb`, `flower_XX.glb`) with cylinder collision (`mu=1.0`), `<enable_wind>true</enable_wind>`, semantic label (`7` = bud, `8` = flower), and SDF target frames (`*_frame`, `*_calyx_frame`, `*_cut_frame`).
   - Attached to its parent branch via `*_ft_joint` (`JointTransmittedWrench`) + `BreakableJointSystem` (`DetachableJoint`).
   - **Minimal detachment thresholds** (in [plant_config.yaml](file:///home/akszayan/lerobot_ws/gazebo/models/jasmine_plant/config/plant_config.yaml)):
     - Buds: `break_force_n = 0.35 N`, `break_torque_nm = 0.025 Nm`
     - Flowers: `break_force_n = 0.25 N`, `break_torque_nm = 0.020 Nm`
   - Publishes JSON events to `/jasmine_plant/detached_events` when detached, and accepts optional manual detach triggers on `/jasmine_plant/detach/<item_id>`.

## Randomizing Plant Geometry & Physics

Edit [plant_config.yaml](file:///home/akszayan/lerobot_ws/gazebo/models/jasmine_plant/config/plant_config.yaml) or pass CLI flags to [generate_jasmine_glb.py](file:///home/akszayan/lerobot_ws/gazebo/models/jasmine_plant/scripts/generate_jasmine_glb.py):

```bash
python3 /home/akszayan/lerobot_ws/gazebo/models/jasmine_plant/scripts/generate_jasmine_glb.py \
  --seed 101 \
  --num-branches 9 \
  --bud-break-force 0.30 \
  --flower-break-force 0.20 \
  --branch-stiffness 0.18
```

## Launching with Wind in Gazebo Harmonic

```bash
source /opt/ros/jazzy/setup.bash
source /home/akszayan/lerobot_ws/setup.bash
gz sim -r /home/akszayan/lerobot_ws/gazebo/worlds/jasmine_wind_showcase.sdf
```

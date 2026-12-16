# Pluckatron ReBot B601-RS Tabletop Simulation (`pluckatron_rebot`)

Dedicated tabletop jasmine-plucking environment for **ReBot Arm B601-RS**, structured like `lerobot_ws/Pluckatron_lerobot` and optimized for B601-RS kinematics, official CAD wrist camera mount, and dual RGB-D perception.

## Architecture

```text
pluckatron_rebot/
├── gazebo/
│   ├── worlds/jasmine_rebot_world.sdf      # Work table (1.10m x 1.25m, z=0.75m), global D435i, potted jasmine_plant
│   └── config/jasmine_rebot_bridge.yaml    # Bridges /global_camera/*, /wrist_camera/*, /jasmine_plant/*
└── src/
    └── pluckatron_rebot_sim/               # ROS 2 Jazzy package
        ├── urdf/rebot_b601_rs_pluckatron.urdf.xacro
        ├── urdf/realsense_d405_gz.urdf.xacro
        ├── config/                         # MoveIt 2 SRDF, controllers, joint limits, kinematics, initial_positions
        ├── meshes/                         # D405_305_Mount.stl, d405_solid.dae, d435i.glb
        ├── rviz/rebot_jasmine_sim.rviz
        ├── scripts/rebot_jasmine_targets.py
        └── launch/rebot_jasmine_sim.launch.py
```

## Hardware & Geometry Alignment

- **Arm Base (`world_to_base`):** `(0.0, -0.30, 0.75)` rotated `+90°` around Z (`yaw = 1.5708`) so `+X` faces `+Y` toward the potted jasmine plant at `(0.0, +0.16, 0.751)`.
- **Ready Hover Pose (`initial_positions.yaml`):** `[0.0, 0.60, 1.00, -0.35, 0.0, 0.0]`, gripper open `0.025 m` per finger (`50 mm` jaw span), positioning `gripper_tcp` (`xyz="-0.015 0 0"` from `gripper_end` between the finger pads) right in front of the canopy.
- **Wrist Camera & Mount:** Official `D405_305_Mount.stl` (`mount_xyz="-0.1201 0.0003 0.0507"`, `mount_rpy="1.5827 0.0024 1.5515"`) holding an **Intel RealSense D405** (`camera_xyz="-0.0003 0.0443 -0.0093"`, `camera_rpy="-0.0225 -1.0448 -1.5460"`), pitching ~30.8° downward across the gripper fingertips directly at the jasmine buds (`~0.32 m` standoff).
- **Global Overhead Camera:** **Intel RealSense D435i** at `(-0.32, -0.82, 1.80)` (`rpy="0 0.77 1.19"`) overlooking the full arm and jasmine bush without arm self-occlusion.
- **Pinch-to-Cut Contact Sensors:** `gripper_left_contact` and `gripper_right_contact` attached to `gripper_left_collision` / `gripper_right_collision` for `BreakableJointSystem`.

## Build & Launch

```bash
source /opt/ros/jazzy/setup.bash
cd /home/akszayan/Pluckatron_ws
colcon build --base-paths src pluckatron_rebot/src --packages-select jasmine_gz_plugins rebotarm_bringup pluckatron_rebot_sim --symlink-install
source install/setup.bash
ros2 launch pluckatron_rebot_sim rebot_jasmine_sim.launch.py
```

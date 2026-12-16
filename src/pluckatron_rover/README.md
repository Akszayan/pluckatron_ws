# `pluckatron_rover`

ROS 2 Jazzy + Gazebo Harmonic integration for the **Pluckatron JSFarm Rover** 4WD skid-steer platform inside the procedural jasmine agricultural farm.

## Contents
- `urdf/jsfarm_rover.urdf.xacro` — 4WD rover URDF with outdoor wheel geometry (`0.68 m` overall width, `0.1651 m` wheel radius), wheel-slip physics (`slip_compliance=0.08`), optional front RealSense D435i RGB-D camera (`with_front_camera:=true`), and `gz_ros2_control` hardware interface.
- `config/diff_4wd.yaml` — `diff_drive_controller` (`platform_velocity_controller`) and `joint_state_broadcaster` configuration (`use_sim_time: True`).
- `config/rover_bridge.yaml` — Gazebo Harmonic <-> ROS 2 bridge for `/clock`, `/rover_camera/*`, and `/jasmine_farm/overview_camera`.
- `launch/jsfarm_rover_farm.launch.py` — Spawns JSFarm Rover in the `col 0 <-> col 1` farm corridor (`x=-2.58, y=-3.60, z=0.22, yaw=1.5708`) with Gazebo GUI (`GZ_PARTITION:=pluckatron_jsfarm_rover` by default).
- `scripts/rover_teleop.py` — Unbuffered arrow-key / WASD / latch teleoperation node publishing sim-time `TwistStamped` to `/platform/cmd_vel`.
- `scripts/cmd_vel_stamper.py` — Converts unstamped `geometry_msgs/Twist` on `/cmd_vel` to `TwistStamped` on `/platform/cmd_vel`.
- `scripts/test_rover_movement.py` — Automated drive & steering verification node.

## Running
```bash
# Terminal 1: Launch Gazebo farm + JSFarm Rover
source /opt/ros/jazzy/setup.bash && source ~/Pluckatron_ws/install/setup.bash
ros2 launch pluckatron_rover jsfarm_rover_farm.launch.py

# Terminal 2: Arrow-key / WASD Teleop
source /opt/ros/jazzy/setup.bash && source ~/Pluckatron_ws/install/setup.bash
ros2 run pluckatron_rover rover_teleop.py
```

### Teleop Controls
| Key | Action |
|---|---|
| `Arrow Up` / `W` / `I` | Drive forward |
| `Arrow Down` / `S` / `,` | Drive reverse |
| `Arrow Left` / `A` / `J` | Turn left (CCW) |
| `Arrow Right` / `D` / `L` | Turn right (CW) |
| `Q` / `E` | Forward arc left / right |
| `Space` / `K` / `X` | Immediate brake / stop |
| `M` | Toggle HOLD (deadman) vs LATCH mode |
| `+` / `-` | Scale linear & angular speed ±15% |
| `Ctrl+C` | Stop cleanly & exit |

# `rebotarm_bringup`

Robot description (`RS` meshes & URDF), hardware/driver parameter files, and launch files for bringing up the **ReBot B601-RS** manipulator.

## Key Files
- `description/RS/` — Hardware meshes, URDF/xacro, and RS variant README ([`description/RS/README.md`](description/RS/README.md)).
- `config/driver_params.yaml`, `config/rebotarm_hardware.yaml` — Serial/CAN motor driver and ros2_control hardware configuration.
- `launch/bringup.launch.py` — Full hardware bringup + RViz (`rviz/rebotarm.rviz`).
- `launch/driver.launch.py` — Standalone Python motor controller node launch.
- `launch/fake_rs_bringup.launch.py` — Simulated/fake RS driver bringup for testing without physical hardware.

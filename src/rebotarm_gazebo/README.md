# `rebotarm_gazebo`

Gazebo Harmonic simulation package for the **ReBot B601-RS** 6-DOF manipulator with `gz_ros2_control` and MoveIt 2 integration.

## Key Files
- `description/rebotarm_rs_gazebo.urdf.xacro` — Gazebo-ready ReBot B601-RS URDF with `gz_ros2_control` plugin.
- `config/gz_ros2_controllers.yaml`, `config/initial_positions_gz.yaml` — Joint trajectory & gripper controller parameters.
- `worlds/empty_rebot.sdf` — Base Gazebo world for arm simulation.
- `launch/gazebo.launch.py` — Launches Gazebo + controller spawners + `robot_state_publisher`.
- `launch/gazebo_moveit.launch.py` — Launches Gazebo simulation paired with MoveIt 2 planning & RViz (`rviz/moveit_gazebo.rviz`).

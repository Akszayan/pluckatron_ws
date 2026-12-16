# `rebotarmcontroller`

Python ROS 2 controller package for the **ReBot B601-RS** manipulator, providing motor hardware communication, fake RS driver simulation, kinematics conversions, and ROS action/service/topic interfaces.

## Modules (`rebotarmcontroller/`)
- `rebotarm_controller.py` — Main controller lifecycle & ROS node entrypoint.
- `hardware_manager.py`, `hardware_config.py`, `motor_passthrough.py` — Motor bus I/O & joint configuration.
- `fake_rs_driver.py` — Drop-in mock driver for dry-run validation without hardware.
- `ros_actions.py`, `ros_services.py`, `ros_publishers.py`, `conversions.py` — ROS 2 action/service handlers and unit conversions.
- `examples/` — Minimal scripts for `move_to`, `move_to_pose`, `gripper_control`, and `gravity_compensation`.

See [`docs/ReBotArmController_ROS2_README.md`](../../docs/ReBotArmController_ROS2_README.md) for full API usage.

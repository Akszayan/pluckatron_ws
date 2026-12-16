# `jasmine_gz_plugins`

Gazebo Harmonic (Gazebo Sim 8) C++ system plugin package for realistic compliant jasmine plant harvesting physics.

## Plugin Built
- `libjasmine_breakable_joint_system.so` (source: `src/BreakableJointSystem.cc`)
  - Monitors joint reaction forces/torques on attached jasmine flower and bud joints.
  - Detaches the joint cleanly once the pulling/harvesting force exceeds the configured break threshold, leaving the plucked flower subject to gravity and collision.

## Environment Hook
Exports `hooks/jasmine_gz_plugins.dsv.in` so `GZ_SIM_SYSTEM_PLUGIN_PATH` resolves automatically when sourcing `install/setup.bash`.

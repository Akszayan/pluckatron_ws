# Pluckatron_ws Asset & Model Structure

Organized assets imported (non-destructively) from `lerobot_ws/Pluckatron_lerobot` and `ReBOT_ws`, filtered to keep only relevant simulation models, camera modules, and **reBot Arm B601-RS** packages while saving disk space.

## Directory Layout (~122 MB Total)

- **`models/jasmine_plant/`** (~39 MB, from `lerobot_ws/Pluckatron_lerobot/gazebo/models/jasmine_plant`)
  - Compliant, wind-swaying & force-detachable *Jasminum sambac* Gazebo Harmonic model (`model.sdf`, `model.config`, `urdf/jasmine_plant.urdf`, `config/`, `scripts/generate_jasmine_glb.py`, `meshes/{parts,branches,pluckables}/`, `meshes/jasmine_plant.glb`).
- **`models/cameras/`** (~19 MB)
  - **`realsense_d405/`** (~2.1 MB): Wrist short-range RGB-D camera config (`realsense_d405.yaml`), xacro/URDFs (`realsense_d405.urdf.xacro`, `urdf/realsense/`, `b601_wrist_d405.urdf`, `rebotarm_rs_with_d405.urdf.xacro`), meshes (`d405_solid.dae`, `d405.stl`, `plug.stl`, `plug_collision.stl`, `D405_305_Mount.stl`), and CAD (`D405_Solid.SLDPRT`, `D405_305_Mount.step`).
  - **`realsense_d435i/`** (~17 MB): Global overhead RGB-D camera config (`realsense_d435i.yaml`), xacro/URDFs (`realsense2.urdf.xacro`, `b601_wrist_d435i.urdf`, `rebotarm_rs_with_d435i.urdf.xacro`), meshes (`d435i.glb`, `d435.dae`, `D435_Gemini2_Mount.stl`), and CAD (`D435_Gemini2_Mount.step`).
- **`models/rebot_b601_rs/`** (64 MB meshes hardlinked with `src/rebotarm_bringup/description/RS/meshes` for zero duplication)
  - Standalone B601-RS URDF (`urdf/ReBot_Arm_RS.urdf`, `ReBot_Arm_RS.csv`), MuJoCo MJCF (`mjcf/rs_arm.xml`, `mjcf/rs_grasp_scene.xml`, `wrist_cameras.json`, `licenses/`), and `meshes/{shared,visual,mujoco_collision}/`.
- **`simulation/`** (~48 KB)
  - `worlds/`: `jasmine_plucking_world.sdf`, `jasmine_showcase.sdf`, `jasmine_wind_showcase.sdf`.
  - `config/`: `jasmine_gz_bridge.yaml`.
  - `scripts/`: `jasmine_realtime_targets.py` (reference Gazebo-to-ROS2 bud/flower pose bridge).
- **`src/`** (ROS 2 Jazzy source packages, B601-RS & Jasmine only)
  - `jasmine_gz_plugins/` — `BreakableJointSystem` Gazebo Harmonic plugin for force-based bud/flower detachment.
  - `rebotarm_bringup/` — B601-RS URDF/meshes, bringup launches, hardware configs (`description/DM/` excluded).
  - `rebotarm_gazebo/` — B601-RS Gazebo Sim xacro, controllers, launch, RViz, and empty world.
  - `rebotarm_moveit_config/` — MoveIt 2 configuration for B601-RS.
  - `rebotarm_moveit_demos/` — MoveIt 2 motion demos.
  - `rebotarm_msgs/` — Custom ROS 2 messages, services, and actions.
  - `rebotarmcontroller/` — ROS 2 hardware controller node.
  - `rebotarm_mujoco_rs/` — MuJoCo physics/kinematic simulation wrapper for B601-RS.
- **`docs/`**
  - Reference documentation from `ReBOT_ws` (`cn_reBot_Arm_B601_RS_ROS2_Integration.md`, `ReBotArmController_ROS2_README.md`, `B601_Camera_Mounts_README.md`, `ReBot_B601_RS_Hardware_README.md`, `model_tools/`).

## Excluded to Save Space (Remain Untouched in Original Workspaces)
- `build/`, `install/`, `log/` artifacts and Python `packages/` venvs.
- `DM` motor variant models & CAD (`~192 MB`).
- `SO-101` arm models/packages (`~45 MB`) and `lerobot` repo (`~35 MB`).
- `reBot_B601_RS` assembly photos & raw full-arm manufacturing STEP files (`~117 MB`), `gemini2`/`uvc32` cameras (`~23 MB`), `community/` images, and `rebotarm_agent`.

## Notes for Next Integration Step
- `simulation/worlds/jasmine_plucking_world.sdf` and camera xacros from `lerobot_ws` still reference `so101_arm` / `package://so101_description/...`; `models/cameras/*/urdf/b601_wrist_*.urdf` reference `../meshes/mounts/...` and `../meshes/realsense/...` from `ReBOT_ws`. When we build the unified `pluckatron_description` and Pluckatron Gazebo world, we will wire B601-RS + D405 + D435i + `jasmine_plant` cleanly to `Pluckatron_ws` package URIs.

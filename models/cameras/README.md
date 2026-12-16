# Camera Simulation Models (`models/cameras/`)

Structured Intel RealSense RGB-D camera assets used for flower perception, eye-in-hand servoing, and mobile rover navigation.

## Contents
- **`realsense_d405/`** — Short-range wrist-mounted stereo depth camera (`config/`, `cad/`, `urdf/`, `meshes/` including `d405.stl`, `d405_solid.dae`, `D405_305_Mount.stl`, and `plug.stl`).
- **`realsense_d435i/`** — Medium-range global / rover front RGB-D + IMU camera (`config/`, `cad/`, `urdf/`, `meshes/` including `d435.dae`, `d435i.glb`, and `D435_Gemini2_Mount.stl`).

## Usage
Models are resolved via `GZ_SIM_RESOURCE_PATH` / `SDF_PATH` using `model://cameras/realsense_d405/...` or `model://cameras/realsense_d435i/...` (e.g. inside [`src/pluckatron_rover/urdf/jsfarm_rover.urdf.xacro`](../../src/pluckatron_rover/urdf/jsfarm_rover.urdf.xacro) and [`pluckatron_rebot`](../../pluckatron_rebot/README.md)). See [`docs/B601_Camera_Mounts_README.md`](../../docs/B601_Camera_Mounts_README.md) for mount geometry details.

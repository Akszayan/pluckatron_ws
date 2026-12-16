# JSFarm Rover Mobile Base Assets (`models/jsfarm_rover/`)

Visual and collision meshes for the **Pluckatron JSFarm Rover**, a 4WD skid-steer outdoor mobile platform sized (`0.68 m` outer wheel width, `0.1651 m` wheel radius, `0.562 m` track, `0.512 m` wheelbase) to navigate narrow (`1.72 m` column spacing) jasmine farm corridors.

## Directory Layout
```text
jsfarm_rover/
├── model.config
└── meshes/
    ├── chassis.dae
    ├── chassis_collision.stl
    ├── livery.dae
    ├── status_lights.dae
    ├── attachments/
    │   ├── bumper.dae
    │   ├── bumper_collision.stl
    │   └── top_plate.dae
    └── drivetrain/
        ├── motor.stl
        ├── suspension_beam.stl
        ├── suspension_spacer.stl
        └── wheels/        # Outdoor rugged tire meshes & collision geometry
```

## ROS 2 & Gazebo Integration
Installed by [`src/pluckatron_rover/CMakeLists.txt`](../../src/pluckatron_rover/CMakeLists.txt) into `package://pluckatron_rover/meshes/` and instantiated in [`src/pluckatron_rover/urdf/jsfarm_rover.urdf.xacro`](../../src/pluckatron_rover/urdf/jsfarm_rover.urdf.xacro).

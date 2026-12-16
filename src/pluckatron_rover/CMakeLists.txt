cmake_minimum_required(VERSION 3.16)
project(pluckatron_rover)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  urdf
  DESTINATION share/${PROJECT_NAME}
)

# Install selective JSFarm Rover 4WD meshes directly from models/jsfarm_rover/meshes so we do
# not duplicate mesh binaries in src/ while keeping package://pluckatron_rover/meshes/ valid.
install(DIRECTORY
  ${CMAKE_CURRENT_SOURCE_DIR}/../../models/jsfarm_rover/meshes
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/cmd_vel_stamper.py
  scripts/rover_teleop.py
  scripts/test_rover_movement.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

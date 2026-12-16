cmake_minimum_required(VERSION 3.16)
project(pluckatron_rebot_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  meshes
  rviz
  urdf
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/rebot_jasmine_targets.py
  scripts/pluck_bud_moveit.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

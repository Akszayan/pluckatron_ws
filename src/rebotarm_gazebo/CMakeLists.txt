cmake_minimum_required(VERSION 3.16)
project(rebotarm_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config description launch rviz worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

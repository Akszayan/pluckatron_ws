cmake_minimum_required(VERSION 3.16)
project(jasmine_gz_plugins)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz-sim8 REQUIRED)

add_library(jasmine_breakable_joint_system SHARED
  src/BreakableJointSystem.cc
)

target_link_libraries(jasmine_breakable_joint_system
  gz-sim8::gz-sim8
)

install(TARGETS jasmine_breakable_joint_system
  LIBRARY DESTINATION lib
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/jasmine_gz_plugins.dsv.in")
ament_package()

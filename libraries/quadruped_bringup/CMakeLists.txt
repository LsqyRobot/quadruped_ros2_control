cmake_minimum_required(VERSION 3.8)
project(quadruped_bringup)

# Consume the global build.sh flag so CMake does not warn for this launch-only package.
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()

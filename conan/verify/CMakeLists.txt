cmake_minimum_required(VERSION 3.16)
project(quadruped_conan_verify LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Versioned MuJoCo lookup catches a stale 3.3.x / 3.14.x installation; the
# unitree_sdk2 lookup is deliberately versionless and un-namespaced, matching
# hardware_unitree_sdk2/CMakeLists.txt and unitree_mujoco/simulate/CMakeLists.txt.
find_package(mujoco 4.2.0 REQUIRED)
find_package(unitree_sdk2 REQUIRED)

foreach(_required_target IN ITEMS mujoco::mujoco unitree_sdk2)
  if(NOT TARGET ${_required_target})
    message(FATAL_ERROR "Expected target not defined: ${_required_target}")
  endif()
endforeach()

message(STATUS "quadruped_conan_verify: mujoco_DIR=${mujoco_DIR}")
message(STATUS "quadruped_conan_verify: unitree_sdk2_DIR=${unitree_sdk2_DIR}")

add_executable(conan_verify main.cpp)
target_link_libraries(conan_verify PRIVATE mujoco::mujoco unitree_sdk2 ${CMAKE_DL_LIBS})

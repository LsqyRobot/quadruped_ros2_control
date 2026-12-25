cmake_minimum_required(VERSION 3.16)
project(conan_test_unitree_sdk2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Deliberately versionless and un-namespaced, exactly like
# hardwares/hardware_unitree_sdk2/CMakeLists.txt and unitree_mujoco.
find_package(unitree_sdk2 REQUIRED)

add_executable(conan_test_unitree_sdk2 main.cpp)
target_link_libraries(conan_test_unitree_sdk2 PRIVATE unitree_sdk2)

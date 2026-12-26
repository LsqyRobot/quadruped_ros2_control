cmake_minimum_required(VERSION 3.16)
project(conan_test_mujoco LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(mujoco 4.2.0 REQUIRED)

add_executable(conan_test_mujoco main.cpp)
target_link_libraries(conan_test_mujoco PRIVATE mujoco::mujoco)

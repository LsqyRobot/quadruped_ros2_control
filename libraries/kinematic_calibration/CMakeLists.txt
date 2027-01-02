cmake_minimum_required(VERSION 3.16)
project(kinematic_calibration VERSION 1.0.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_path(TINYXML2_INCLUDE_DIR tinyxml2.h)
find_library(TINYXML2_LIBRARY tinyxml2)
if(NOT TINYXML2_INCLUDE_DIR OR NOT TINYXML2_LIBRARY)
    message(FATAL_ERROR "Install TinyXML-2 (libtinyxml2-dev)")
endif()

add_library(kinematic_calibration src/model.cpp src/urdf.cpp src/solver.cpp)
add_library(kinematic_calibration::kinematic_calibration ALIAS kinematic_calibration)
set_target_properties(kinematic_calibration PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(kinematic_calibration PUBLIC cxx_std_17)
target_include_directories(kinematic_calibration
    PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>" "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
    PRIVATE ${TINYXML2_INCLUDE_DIR})
target_link_libraries(kinematic_calibration PUBLIC Eigen3::Eigen
    PRIVATE "$<BUILD_INTERFACE:${TINYXML2_LIBRARY}>" "$<INSTALL_INTERFACE:tinyxml2>")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(kinematic_calibration PRIVATE -Wall -Wextra -Wpedantic)
endif()

set(configdir ${CMAKE_INSTALL_LIBDIR}/cmake/kinematic_calibration)
configure_package_config_file(cmake/config.cmake.in kinematic_calibrationConfig.cmake INSTALL_DESTINATION ${configdir})
write_basic_package_version_file(kinematic_calibrationConfigVersion.cmake COMPATIBILITY SameMajorVersion)
install(TARGETS kinematic_calibration EXPORT CalibrationTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR} LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR} RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT CalibrationTargets NAMESPACE kinematic_calibration:: DESTINATION ${configdir})
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/kinematic_calibrationConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/kinematic_calibrationConfigVersion.cmake" DESTINATION ${configdir})

include(CTest)
if(BUILD_TESTING)
    add_executable(calibration_tests tests/core.cpp)
    target_link_libraries(calibration_tests PRIVATE kinematic_calibration)
    add_test(NAME calibration_core COMMAND calibration_tests)
endif()

option(CALIBRATION_PYTHON "Build the optional Python interface" OFF)
if(CALIBRATION_PYTHON)
    find_package(Python3 COMPONENTS Interpreter Development.Module REQUIRED)
    find_package(pybind11 CONFIG REQUIRED)
    pybind11_add_module(_kinematic_calibration NO_EXTRAS python/bindings.cpp)
    target_link_libraries(_kinematic_calibration PRIVATE kinematic_calibration)
    if(BUILD_TESTING)
        set(python_test ${CMAKE_COMMAND} -E env
            "PYTHONPATH=$<TARGET_FILE_DIR:_kinematic_calibration>:${CMAKE_CURRENT_SOURCE_DIR}/python"
            PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 "${Python3_EXECUTABLE}")
        add_test(NAME calibration_python COMMAND ${python_test} "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_interface.py" -v)
        add_test(NAME calibration_stress COMMAND ${python_test} "${CMAKE_CURRENT_SOURCE_DIR}/tests/stress.py")
    endif()
endif()

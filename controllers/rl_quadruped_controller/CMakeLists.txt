cmake_minimum_required(VERSION 3.18 FATAL_ERROR)
set(CMAKE_CXX_STANDARD 17)
project(rl_quadruped_controller)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)

# v0.0.3: inference runtimes are behind the pure-virtual rl_inference package.
# TorchScript/ONNX/MNN are discovered there and selected at runtime from
# robot_control.yaml (`inference_backend`).
find_package(rl_inference REQUIRED)
find_package(yaml-cpp REQUIRED)

set(dependencies
        pluginlib
        rcpputils
        controller_interface
        rclcpp_action
        realtime_tools
        control_input_msgs
        std_msgs
        ament_index_cpp
        controller_common
)

# find dependencies
foreach (Dependency IN ITEMS ${dependencies})
    find_package(${Dependency} REQUIRED)
endforeach ()

add_library(${PROJECT_NAME} SHARED
        src/RlQuadrupedController.cpp

        src/FSM/StateRL.cpp
        src/FSM/PolicyState.cpp

        src/observation/ObservationHistory.cpp
        src/observation/ProprioceptiveObservation.cpp

        src/model/PolicyModelConfig.cpp
        src/model/RLModelManager.cpp

)
target_include_directories(${PROJECT_NAME}
        PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:include>"
        PRIVATE
        ${YAML_CPP_INCLUDE_DIR})
target_link_libraries(${PROJECT_NAME} PUBLIC
        rl_inference::rl_inference
        yaml-cpp
)
ament_target_dependencies(
        ${PROJECT_NAME} PUBLIC
        ${dependencies}
)

pluginlib_export_plugin_description_file(controller_interface rl_quadruped_controller.xml)

install(
        DIRECTORY include/
        DESTINATION include
)

install(
        TARGETS ${PROJECT_NAME}
        EXPORT export_${PROJECT_NAME}
        ARCHIVE DESTINATION lib/${PROJECT_NAME}
        LIBRARY DESTINATION lib/${PROJECT_NAME}
        RUNTIME DESTINATION bin
)

install(
        DIRECTORY launch
        DESTINATION share/${PROJECT_NAME}/
)

ament_export_dependencies(${dependencies} rl_inference)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if (BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_observation_pipeline test/test_observation_pipeline.cpp)
    target_link_libraries(test_observation_pipeline ${PROJECT_NAME})

    ament_add_gtest(test_model_manager test/test_model_manager.cpp)
    target_link_libraries(test_model_manager ${PROJECT_NAME})

    ament_add_gtest(test_policy_state test/test_policy_state.cpp)
    target_link_libraries(test_policy_state ${PROJECT_NAME})

    # The RL package carries legacy upstream sources that predate the ament
    # linters; keep its test target focused on the observation pipeline gtest.
    # (rl_inference and the core guide package keep their normal lint setup.)
endif ()

ament_package()

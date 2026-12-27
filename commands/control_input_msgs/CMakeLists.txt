cmake_minimum_required(VERSION 3.8)
project(control_input_msgs)

find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/Inputs.msg"
        "action/StandUp.action"
        DEPENDENCIES action_msgs
)

ament_package()

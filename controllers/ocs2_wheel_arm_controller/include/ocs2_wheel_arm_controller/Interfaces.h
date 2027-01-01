#pragma once

#include "ocs2_wheel_arm_controller/Model.h"

namespace wheel_arm {
// Describe the memory behind each interface once, both for hardware exports
// and controller claims. No assumptions about ResourceManager ordering.
struct Port {
    std::string prefix;
    std::string type;
    double* value;
    std::string name() const { return prefix + "/" + type; }
};

inline std::vector<Port> states(Observation& o) {
    std::vector<Port> ports{{"scene", "time", &o.time},      {"scene", "base_x", &o.state[0]}, {"scene", "base_y", &o.state[1]}, {"scene", "base_yaw", &o.state[2]},
                            {"scene", "base_z", &o.z},       {"scene", "pitch", &o.pitch},     {"scene", "roll", &o.roll},       {"scene", "speed", &o.speed},
                            {"scene", "door", &o.door},      {"scene", "lever", &o.lever},     {"scene", "force", &o.force},     {"scene", "collision", &o.collision},
                            {"scene", "hinge_x", &o.hingeX}, {"scene", "hinge_y", &o.hingeY},  {"scene", "handle_z", &o.handleZ}};
    for (size_t i = 0; i < wheelNames.size(); ++i) ports.push_back({wheelNames[i], "position", &o.wheel[i]});
    for (size_t i = 0; i < armNames.size(); ++i) ports.push_back({armNames[i], "position", &o.state[3 + i]});
    for (size_t i = 0; i < stanceNames.size(); ++i) ports.push_back({stanceNames[i], "position", &o.stance[i]});
    return ports;
}

inline std::vector<Port> commands(Command& command) {
    std::vector<Port> ports;
    for (size_t i = 0; i < wheelNames.size(); ++i) ports.push_back({wheelNames[i], "velocity", &command.wheels[i]});
    for (size_t i = 0; i < armNames.size(); ++i) ports.push_back({armNames[i], "position", &command.arm[i]});
    return ports;
}
}  // namespace wheel_arm

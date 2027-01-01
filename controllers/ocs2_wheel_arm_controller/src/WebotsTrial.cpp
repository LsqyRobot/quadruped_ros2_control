// Independent ODE cross-check. Only motor targets and quit are written to Webots.
#include <webots/device.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/robot.h>
#include <webots/supervisor.h>
#include <webots/touch_sensor.h>

#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>

#include "ocs2_wheel_arm_controller/Experiment.h"

namespace wheel_arm {
namespace {
constexpr int stepMs = 2;
using Clock = std::chrono::steady_clock;

WbDeviceTag device(const std::string& name) {
    auto id = wb_robot_get_device(name.c_str());
    if (!id) throw std::invalid_argument("unknown Webots device " + name);
    return id;
}

WbNodeRef node(const char* name) {
    auto ref = wb_supervisor_node_get_from_def(name);
    if (!ref) throw std::invalid_argument(std::string("unknown Webots node ") + name);
    return ref;
}

struct Joint {
    WbDeviceTag motor, encoder;
    explicit Joint(const std::string& name) : motor(device(name)), encoder(device("q_" + name)) {
        wb_position_sensor_enable(encoder, stepMs);
        // Leave servo headroom below the motor rating. A saturated ODE
        // constraint can otherwise report slightly over the set torque.
        wb_motor_set_available_torque(motor, .98 * wb_motor_get_max_torque(motor));
        wb_motor_enable_torque_feedback(motor, stepMs);
    }
    double angle() const { return wb_position_sensor_get_value(encoder); }
    double effort() const { return std::abs(wb_motor_get_torque_feedback(motor)) / wb_motor_get_max_torque(motor); }
};

struct World {
    WbNodeRef base = node("base_link"), door = node("door"), handle = node("handle"), tip = node("TIP");
    WbDeviceTag sensor = device("pad");
    WbNodeRef frame = node("FRAME"), keeper = node("keeper");
    int grip = wb_supervisor_node_get_id(handle), pad = wb_supervisor_node_get_id(tip);
    std::vector<int> tire;
    std::vector<Joint> wheels, arm, legs;
    double origin = 0., effort = 0.;
    bool bolt = false, reportedCollision = false;
    Vec3 tool;
    Observation o;

    World() {
        if (wb_robot_get_basic_time_step() != stepMs) throw std::invalid_argument("unexpected Webots clock");
        for (auto part : {base, door, handle, tip}) wb_supervisor_node_enable_pose_tracking(part, stepMs, nullptr);
        for (auto part : {base, frame, keeper}) wb_supervisor_node_enable_contact_points_tracking(part, stepMs, true);
        wb_touch_sensor_enable(sensor, stepMs);
        for (const auto& name : wheelNames) {
            tire.push_back(wb_supervisor_node_get_id(node(name.c_str())));
            wheels.emplace_back(name);
            wb_motor_set_position(wheels.back().motor, INFINITY);
            wb_motor_set_velocity(wheels.back().motor, 0.);
        }
        for (const auto& name : armNames) arm.emplace_back(name);
        for (const auto& name : stanceNames) legs.emplace_back(name);
        // No motor targets change during the passive sensor initialization.
        if (wb_robot_step(stepMs) == -1) throw std::runtime_error("Webots unavailable");
        origin = wb_robot_get_time();
        read();
        for (const auto& leg : legs) wb_motor_set_position(leg.motor, leg.angle());
    }

    void contacts() {
        // Webots identifies the contacting solid in each subtree. Match the
        // two world-space point sets, rather than treating node_id as a peer.
        int n = 0, count = 0, strikes = 0;
        const auto* robot = wb_supervisor_node_get_contact_points(base, true, &n);
        const auto* leaf = wb_supervisor_node_get_contact_points(frame, true, &count);
        const auto* latch = wb_supervisor_node_get_contact_points(keeper, true, &strikes);
        auto isHandle = [&](const WbContactPoint& point) {
            for (int i = 0; i < count; ++i)
                if (leaf[i].node_id == grip && (Eigen::Map<const Vec3>(leaf[i].point) - Eigen::Map<const Vec3>(point.point)).norm() < 1e-5) return true;
            return false;
        };
        bolt = false;
        for (int i = 0; i < strikes; ++i)
            if (isHandle(latch[i])) bolt = true;
        o.collision = 0.;
        o.force = 0.;
        for (int i = 0; i < n; ++i) {
            const auto& p = robot[i];
            if (std::find(tire.begin(), tire.end(), p.node_id) != tire.end() && std::abs(p.point[2]) < .003) continue;
            if (p.node_id == pad && isHandle(p))
                o.force = Eigen::Map<const Vec3>(wb_touch_sensor_get_values(sensor)).norm();
            else {
                if (!reportedCollision) {
                    std::cerr << "unexpected contact at " << o.time << " s, solid " << p.node_id << ", point " << Eigen::Map<const Vec3>(p.point).transpose() << std::endl;
                    reportedCollision = true;
                }
                o.collision = 1.;
            }
        }
    }

    void read() {
        const auto* b = wb_supervisor_node_get_pose(base, nullptr);
        o.time = wb_robot_get_time() - origin;
        o.speed = o.time > 0. ? std::hypot(b[3] - o.state[0], b[7] - o.state[1]) / .002 : 0.;
        o.state.head<3>() << b[3], b[7], std::atan2(b[4], b[0]);
        o.z = b[11];
        o.roll = std::atan2(b[9], b[10]);
        o.pitch = std::asin(std::clamp(-b[8], -1., 1.));
        const auto* a = wb_supervisor_node_get_pose(door, nullptr);
        o.door = std::atan2(a[4], a[0]);
        o.hingeX = a[3];
        o.hingeY = a[7];
        const auto* h = wb_supervisor_node_get_pose(handle, nullptr);
        o.lever = std::atan2(-h[9], h[10]);
        o.handleZ = h[11];
        const auto* p = wb_supervisor_node_get_pose(tip, nullptr);
        for (int i = 0; i < 3; ++i) tool[i] = p[4 * i + 3] + kReach * p[4 * i] - kDrop * p[4 * i + 2];
        for (size_t i = 0; i < wheels.size(); ++i) o.wheel[i] = wheels[i].angle();
        for (size_t i = 0; i < legs.size(); ++i) o.stance[i] = legs[i].angle();
        for (size_t i = 0; i < arm.size(); ++i) o.state[3 + i] = arm[i].angle();
        contacts();
        effort = 0.;
        for (const auto* joints : {&wheels, &legs, &arm})
            for (const auto& joint : *joints) effort = std::max(effort, joint.effort());
    }

    void step(const Command& cmd) {
        for (size_t i = 0; i < wheels.size(); ++i) wb_motor_set_velocity(wheels[i].motor, cmd.wheels[i]);
        for (size_t i = 0; i < arm.size(); ++i) wb_motor_set_position(arm[i].motor, cmd.arm[i]);
        if (wb_robot_step(stepMs) == -1) throw std::runtime_error("unexpected Webots shutdown");
        read();
    }
};

int run(const char* path, const char* mode) {
    World world;
    const auto& o = world.o;
    Experiment trial(mode, o);
    std::ofstream csv(path);
    csv.exceptions(std::ios::failbit | std::ios::badbit);
    csv << std::setprecision(11) << "sim_s,wall_s,solve_ms,phase,x,y,yaw,z,pitch,roll,speed,door,lever,force,collision_flag,keeper_contact,effort_ratio,tool_x,tool_y,tool_z";
    for (const auto& group : {&world.wheels, &world.arm, &world.legs}) {
        for (const auto& joint : *group) csv << ',' << wb_device_get_name(joint.motor);
    }
    for (const auto& name : wheelNames) csv << ",cmd_" << name;
    for (const auto& name : armNames) csv << ",cmd_" << name;
    csv << '\n';
    const auto clock = Clock::now();
    std::string last;
    while (!trial.finished(o.time)) {
        trial.update(o);
        if (last != trial.phase) {
            std::cout << std::fixed << std::setprecision(4) << o.time << " " << trial.phase << " base=" << o.state.head<3>().transpose() << " z=" << o.z << " tool=" << world.tool.transpose()
                      << " door=" << o.door / kDegree << " lever=" << o.lever / kDegree << " force=" << o.force << " collision=" << o.collision << " " << trial.reason() << std::endl;
            last = trial.phase;
        }
        csv << o.time << ',' << std::chrono::duration<double>(Clock::now() - clock).count() << ',' << trial.solveMs << ',' << trial.phase;
        for (double v : o.state.head<3>()) csv << ',' << v;
        csv << ',' << o.z << ',' << o.pitch << ',' << o.roll << ',' << o.speed << ',' << o.door << ',' << o.lever << ',' << o.force << ',' << o.collision << ',' << world.bolt << ',' << world.effort;
        for (double v : world.tool) csv << ',' << v;
        for (double v : o.wheel) csv << ',' << v;
        for (double v : o.state.tail<6>()) csv << ',' << v;
        for (double v : o.stance) csv << ',' << v;
        for (double v : trial.command.wheels) csv << ',' << v;
        for (double v : trial.command.arm) csv << ',' << v;
        csv << '\n';
        world.step(trial.command);
    }
    csv.close();
    return trial.result();
}
}  // namespace
}  // namespace wheel_arm

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    wb_robot_init();
    int result = 2;
    try {
        result = wheel_arm::run(argv[1], argv[2]);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
    }
    wb_supervisor_simulation_quit(0);
    wb_robot_cleanup();
    return result;
}

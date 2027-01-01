#pragma once

#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace wheel_arm {
using Arm = Eigen::Matrix<double, 6, 1>;
using Wheels = Eigen::Vector4d;
using State = Eigen::Matrix<double, 9, 1>;  // x, y, yaw, q1..6
using Input = Eigen::Matrix<double, 8, 1>;  // forward, turn, dq1..6
using Vec3 = Eigen::Vector3d;
using Rot = Eigen::Matrix3d;
constexpr double kRadius = .086, kHalfTrack = .219;
constexpr double kPeriod = .020;
constexpr double kMaxContact = 35.;
constexpr double kDegree = M_PI / 180.;
inline const std::array<std::string, 4> wheelNames{"FL_foot", "FR_foot", "RL_foot", "RR_foot"};
inline const std::array<std::string, 6> armNames{"arm_yaw", "shoulder", "elbow", "wrist_pitch", "wrist_yaw", "wrist_roll"};
inline const Arm lower = (Arm() << -1.8, -.5, -2.7, -2.4, -2.1, -2.8).finished();
inline const Arm upper = (Arm() << 1.8, 2.5, -.15, 2.4, 2.1, 2.8).finished();
inline const Input speedLimit = (Input() << .40, .6, 1.2, 1.2, 1.5, 1.5, 1.6, 1.6).finished();

inline const std::vector<std::string> stanceNames = [] {
    std::vector<std::string> result;
    for (const auto& wheel : wheelNames)
        for (const auto* joint : {"hip", "thigh", "calf"}) result.emplace_back(wheel.substr(0, 3) + joint);
    return result;
}();

struct Observation {
    double time = 0;
    State state = State::Zero();
    double z = 0, pitch = 0, roll = 0, speed = 0;
    double door = 0, lever = 0, force = 0, collision = 0;
    double hingeX = 0, hingeY = 0, handleZ = 0;
    Wheels wheel = Wheels::Zero();
    std::vector<double> stance = std::vector<double>(stanceNames.size());
};

struct Command {
    Wheels wheels = Wheels::Zero();  // rad/s
    Arm arm = Arm::Zero();           // rad
};

inline Wheels differential(double v, double omega) {
    const double left = (v - kHalfTrack * omega) / kRadius;
    const double right = (v + kHalfTrack * omega) / kRadius;
    return {left, right, left, right};
}

inline Rot yawRotation(double angle) { return Eigen::AngleAxisd(angle, Vec3::UnitZ()).toRotationMatrix(); }

// The six axes in shoulder coordinates. Tool origin is on the underside of
// the wrist, over the handle. Keep this chain in sync with the simulated arm.
constexpr double kMountX = .065, kMountZ = .205, kUpper = .40, kFore = .37, kReach = .155, kDrop = .04;

struct ToolPose {
    Vec3 p;
    Rot rotation;
    Eigen::Matrix<double, 6, 9> jacobian;
};

inline ToolPose forward(const State& x) {
    const Vec3 z = Vec3::UnitZ(), y = -Vec3::UnitY(), axisX = Vec3::UnitX();
    const Vec3 base{x[0], x[1], 0.};
    const Vec3 shoulder = base + yawRotation(x[2]) * Vec3(kMountX, 0., kMountZ);
    Rot rotation = yawRotation(x[2] + x[3]);
    const Vec3 pitch = rotation * y;
    rotation *= Eigen::AngleAxisd(x[4], y).toRotationMatrix();
    const Vec3 elbow = shoulder + rotation * Vec3(kUpper, 0., 0.);
    rotation *= Eigen::AngleAxisd(x[5], y).toRotationMatrix();
    const Vec3 wrist = elbow + rotation * Vec3(kFore, 0., 0.);
    rotation *= Eigen::AngleAxisd(x[6], y).toRotationMatrix();
    const Vec3 wristYaw = rotation * z;
    rotation *= Eigen::AngleAxisd(x[7], z).toRotationMatrix();
    const Vec3 wristRoll = rotation * axisX;
    rotation *= Eigen::AngleAxisd(x[8], axisX).toRotationMatrix();
    ToolPose out;
    out.rotation = rotation;
    out.p = wrist + rotation * Vec3(kReach, 0., -kDrop);
    out.jacobian.setZero();
    out.jacobian.topLeftCorner<2, 2>().setIdentity();
    auto revolute = [&](int j, const Vec3& axis, const Vec3& origin) {
        out.jacobian.col(j).head<3>() = axis.cross(out.p - origin);
        out.jacobian.col(j).tail<3>() = axis;
    };
    revolute(2, z, base);
    revolute(3, z, shoulder);
    revolute(4, pitch, shoulder);
    revolute(5, pitch, elbow);
    revolute(6, pitch, wrist);
    revolute(7, wristYaw, wrist);
    revolute(8, wristRoll, wrist);
    return out;
}
}  // namespace wheel_arm

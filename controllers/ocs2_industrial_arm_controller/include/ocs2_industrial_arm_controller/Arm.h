#pragma once

#include <Eigen/Core>
#include <memory>
#include <string>
#include <vector>

namespace industrial_arm {
constexpr int kAxes = 6;
constexpr double kPeriod = .02;
constexpr int kSamples = 19;
using Joint = Eigen::Matrix<double, kAxes, 1>;
using Matrix = Eigen::Matrix<double, kAxes, kAxes>;
using Vec3 = Eigen::Vector3d;
using Rotation = Eigen::Matrix3d;

struct Pose {
    Vec3 position;
    Rotation rotation;
};

struct Dynamics {
    Matrix inertia;
    Joint bias;
};

// URDF is the common source, KDL and MuJoCo compute the tool frame separately.
class Model {
   public:
    explicit Model(const std::string& path);
    Pose forward(const Joint& q, Matrix* jacobian = nullptr) const;
    Dynamics dynamics(const Joint& q, const Joint& v) const;
    const Joint& lower() const { return lower_; }
    const Joint& upper() const { return upper_; }
    const Joint& velocity() const { return velocity_; }
    const Joint& speed() const { return speed_; }
    const std::vector<std::string>& names() const { return names_; }

   private:
    struct Chain;
    std::shared_ptr<const Chain> chain_;
    Joint lower_, upper_, velocity_, speed_;
    std::vector<std::string> names_;
};

class Mpc {
   public:
    explicit Mpc(const Model& model);
    ~Mpc();
    void reset();
    Joint solve(double time, const Joint& q, const Eigen::MatrixXd& reference);

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace industrial_arm

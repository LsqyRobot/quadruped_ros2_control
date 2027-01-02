#include <urdf/model.h>

#include <kdl/chaindynparam.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <stdexcept>

#include "ocs2_industrial_arm_controller/Arm.h"

namespace industrial_arm {
struct Model::Chain {
    KDL::Chain chain;
};

Model::Model(const std::string& path) {
    urdf::Model robot;
    KDL::Tree tree;
    auto link = std::make_shared<Chain>();
    if (!robot.initFile(path) || !kdl_parser::treeFromUrdfModel(robot, tree) || !tree.getChain("base_link", "tool0", link->chain) || link->chain.getNrOfJoints() != kAxes) {
        throw std::runtime_error("Expected a six-axis URDF from base_link to tool0");
    }
    for (const auto& segment : link->chain.segments) {
        if (segment.getJoint().getType() == KDL::Joint::None) continue;
        const auto joint = robot.getJoint(segment.getJoint().getName());
        if (!joint || joint->type != urdf::Joint::REVOLUTE || !joint->limits) throw std::runtime_error("Missing URDF revolute joint limits");
        const auto i = names_.size();
        names_.push_back(joint->name);
        lower_[i] = joint->limits->lower;
        upper_[i] = joint->limits->upper;
        velocity_[i] = joint->limits->velocity;
    }
    if (!lower_.allFinite() || !upper_.allFinite() || !velocity_.allFinite() || (upper_ - lower_).minCoeff() < .1 || velocity_.minCoeff() <= 0) throw std::runtime_error("Invalid URDF limits");
    speed_ = velocity_.cwiseMin(1.35);
    chain_ = link;
}

Pose Model::forward(const Joint& q, Matrix* jacobian) const {
    if (!q.allFinite()) throw std::invalid_argument("Non-finite joint state");
    KDL::JntArray x(kAxes);
    x.data = q;
    KDL::Frame frame;
    if (KDL::ChainFkSolverPos_recursive(chain_->chain).JntToCart(x, frame) < 0) throw std::runtime_error("KDL forward kinematics failed");
    if (jacobian) {
        KDL::Jacobian jac(kAxes);
        if (KDL::ChainJntToJacSolver(chain_->chain).JntToJac(x, jac) < 0) throw std::runtime_error("KDL Jacobian failed");
        *jacobian = jac.data;
    }
    return {Eigen::Map<const Vec3>(frame.p.data), Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(frame.M.data)};
}

// Independent mass and bias calculations for the second dynamics check.
Dynamics Model::dynamics(const Joint& q, const Joint& v) const {
    if (!q.allFinite() || !v.allFinite()) throw std::invalid_argument("Non-finite state");
    KDL::JntArray x(kAxes), dx(kAxes), c(kAxes), g(kAxes);
    x.data = q;
    dx.data = v;
    KDL::JntSpaceInertiaMatrix m(kAxes);
    KDL::ChainDynParam calc(chain_->chain, KDL::Vector(0., 0., -9.81));
    if (calc.JntToMass(x, m) < 0 || calc.JntToCoriolis(x, dx, c) < 0 || calc.JntToGravity(x, g) < 0) throw std::runtime_error("KDL inverse dynamics failed");
    return {m.data, c.data + g.data};
}
}  // namespace industrial_arm

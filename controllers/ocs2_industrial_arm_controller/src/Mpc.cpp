#include <ocs2_core/cost/QuadraticStateInputCost.h>
#include <ocs2_core/initialization/DefaultInitializer.h>
#include <ocs2_core/penalties/penalties/SquaredHingePenalty.h>
#include <ocs2_core/soft_constraint/StateInputSoftBoxConstraint.h>
#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_oc/rollout/TimeTriggeredRollout.h>

#include <Eigen/Geometry>
#include <stdexcept>

#include "ocs2_industrial_arm_controller/Arm.h"

namespace industrial_arm {
namespace {
using namespace ocs2;

class Integrator final : public SystemDynamicsBase {
   public:
    Integrator* clone() const override { return new Integrator(*this); }
    vector_t computeFlowMap(double, const vector_t&, const vector_t& u, const PreComputation&) override { return u; }
    VectorFunctionLinearApproximation linearApproximation(double, const vector_t&, const vector_t& u, const PreComputation&) override {
        auto a = VectorFunctionLinearApproximation::Zero(kAxes, kAxes, kAxes);
        a.f = u;
        a.dfdu.setIdentity();
        return a;
    }
};

// Targets have either six joint values or twelve Cartesian entries. Never
// subtract a Cartesian reference from the six-dimensional state.
class RateCost final : public QuadraticStateInputCost {
   public:
    RateCost() : QuadraticStateInputCost(Matrix::Zero(), .08 * Matrix::Identity()) {}
    RateCost* clone() const override { return new RateCost(*this); }
    std::pair<vector_t, vector_t> getStateInputDeviation(double, const vector_t& x, const vector_t& u, const TargetTrajectories&) const override { return {x, u}; }
};

using RowRotation = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;

// The three world axes of tool0 are a continuous orientation residual.
// D(R_i)/Dq = -skew(R_i) Jw. The sum of the three Gauss-Newton terms is 2 Jw' Jw.
class TargetCost final : public StateCost {
   public:
    TargetCost(const Model& model, double scale) : model_(model), scale_(scale) {}
    TargetCost* clone() const override { return new TargetCost(*this); }

    double getValue(double t, const vector_t& x, const TargetTrajectories& ref, const PreComputation&) const override {
        auto goal = ref.getDesiredState(t);
        if (goal.size() == kAxes) return .5 * scale_ * jointWeight * (x - goal).squaredNorm();
        const Pose p = model_.forward(x);
        return .5 * scale_ * (positionWeight * (p.position - goal.head<3>()).squaredNorm() + rotationWeight * (p.rotation - Eigen::Map<const RowRotation>(goal.data() + 3)).squaredNorm());
    }

    ScalarFunctionQuadraticApproximation getQuadraticApproximation(double t, const vector_t& x, const TargetTrajectories& ref, const PreComputation&) const override {
        const auto goal = ref.getDesiredState(t);
        auto result = ScalarFunctionQuadraticApproximation::Zero(kAxes);
        if (goal.size() == kAxes) {
            result.f = .5 * scale_ * jointWeight * (x - goal).squaredNorm();
            result.dfdx = scale_ * jointWeight * (x - goal);
            result.dfdxx = scale_ * jointWeight * Matrix::Identity();
            return result;
        }
        Matrix jac;
        const Pose p = model_.forward(x, &jac);
        const Vec3 dp = p.position - goal.head<3>();
        const Rotation dR = p.rotation - Eigen::Map<const RowRotation>(goal.data() + 3);
        const auto j = jac.topRows<3>();
        const auto w = jac.bottomRows<3>();
        Vec3 angular = Vec3::Zero();
        for (int i = 0; i < 3; ++i) angular += p.rotation.col(i).cross(dR.col(i));
        result.f = .5 * scale_ * (positionWeight * dp.squaredNorm() + rotationWeight * dR.squaredNorm());
        result.dfdx = scale_ * (positionWeight * j.transpose() * dp + rotationWeight * w.transpose() * angular);
        result.dfdxx = scale_ * (positionWeight * j.transpose() * j + 2. * rotationWeight * w.transpose() * w);
        return result;
    }

   private:
    static constexpr double positionWeight = 5200., rotationWeight = 105., jointWeight = 160.;
    Model model_;
    double scale_;
};

std::unique_ptr<StateInputSoftBoxConstraint> limits(const Model& m) {
    using Box = StateInputSoftBoxConstraint::BoxConstraint;
    std::vector<Box> angles(kAxes), rates(kAxes);
    auto set = [](Box& b, size_t i, double lo, double hi) {
        b.index = i;
        b.lowerBound = lo;
        b.upperBound = hi;
        b.penaltyPtr = std::make_unique<SquaredHingePenalty>(SquaredHingePenalty::Config(400., 0.));
    };
    for (int i = 0; i < kAxes; ++i) {
        set(angles[i], i, m.lower()[i] + .035, m.upper()[i] - .035);
        set(rates[i], i, -m.speed()[i], m.speed()[i]);
    }
    return std::make_unique<StateInputSoftBoxConstraint>(std::move(angles), std::move(rates));
}
}  // namespace

struct Mpc::Impl {
    Model model;
    std::unique_ptr<ocs2::GaussNewtonDDP_MPC> mpc;
    std::unique_ptr<ocs2::MPC_MRT_Interface> mrt;
    int columns = 0;

    explicit Impl(const Model& robot) : model(robot) {
        using namespace ocs2;
        OptimalControlProblem problem;
        problem.dynamicsPtr = std::make_unique<Integrator>();
        problem.costPtr->add("rate", std::make_unique<RateCost>());
        problem.stateCostPtr->add("tracking", std::make_unique<TargetCost>(model, 1.));
        problem.finalCostPtr->add("terminal", std::make_unique<TargetCost>(model, .08));
        problem.softConstraintPtr->add("bounds", limits(model));
        mpc::Settings settings;
        settings.timeHorizon_ = kPeriod * (kSamples - 1);
        settings.solutionTimeWindow_ = .1;
        ddp::Settings ddp;
        ddp.algorithm_ = ddp::Algorithm::ILQR;
        ddp.maxNumIterations_ = 2;
        ddp.nThreads_ = 1;
        ddp.threadPriority_ = 0;
        ddp.timeStep_ = kPeriod;
        rollout::Settings rollout;
        rollout.timeStep = kPeriod;
        rollout.integratorType = IntegratorType::RK4;
        mpc = std::make_unique<GaussNewtonDDP_MPC>(settings, ddp, TimeTriggeredRollout(*problem.dynamicsPtr, rollout), problem, DefaultInitializer(kAxes));
        mrt = std::make_unique<MPC_MRT_Interface>(*mpc);
    }
};

Mpc::Mpc(const Model& model) : impl_(std::make_unique<Impl>(model)) {}
Mpc::~Mpc() = default;
void Mpc::reset() { impl_->columns = 0; }

Joint Mpc::solve(double time, const Joint& q, const Eigen::MatrixXd& reference) {
    if (!std::isfinite(time) || time < 0 || !q.allFinite() || !reference.allFinite() || reference.rows() != kSamples || (reference.cols() != kAxes && reference.cols() != 12))
        throw std::invalid_argument("Invalid MPC state or horizon");
    const Model& robot = impl_->model;
    ocs2::TargetTrajectories target;
    for (int i = 0; i < kSamples; ++i) {
        const ocs2::vector_t row = reference.row(i).transpose();
        if (row.size() == kAxes) {
            if ((row - robot.lower()).minCoeff() < 0 || (robot.upper() - row).minCoeff() < 0) throw std::invalid_argument("Joint target outside URDF limits");
        } else {
            const Eigen::Map<const RowRotation> r(row.data() + 3);
            if (std::abs(r.determinant() - 1.) > 1.e-6 || !(r.transpose() * r).isIdentity(1.e-6)) throw std::invalid_argument("Invalid target rotation");
        }
        target.timeTrajectory.push_back(time + kPeriod * i);
        target.stateTrajectory.push_back(row);
        target.inputTrajectory.push_back(Joint::Zero());
    }
    auto& mrt = *impl_->mrt;
    if (impl_->columns != reference.cols()) {
        mrt.resetMpcNode(target);
        impl_->columns = reference.cols();
    } else {
        mrt.getReferenceManager().setTargetTrajectories(std::move(target));
    }
    ocs2::SystemObservation obs;
    obs.time = time;
    obs.state = q;
    obs.input = Joint::Zero();
    mrt.setCurrentObservation(obs);
    mrt.advanceMpc();
    if (!mrt.updatePolicy()) throw std::runtime_error("No new OCS2 policy");
    ocs2::vector_t x, u;
    size_t mode;
    mrt.evaluatePolicy(time, q, x, u, mode);
    if (u.size() != kAxes || !u.allFinite() || !x.allFinite()) throw std::runtime_error("Invalid OCS2 policy");
    const Joint lo = (-robot.speed()).cwiseMax((robot.lower().array() + .02 - q.array()).matrix() / kPeriod);
    const Joint hi = robot.speed().cwiseMin((robot.upper().array() - .02 - q.array()).matrix() / kPeriod);
    if ((hi - lo).minCoeff() < 0) throw std::runtime_error("State outside controller range");
    return u.cwiseMax(lo).cwiseMin(hi);
}
}  // namespace industrial_arm

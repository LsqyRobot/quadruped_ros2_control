#include "ocs2_wheel_arm_controller/MobileMpc.h"

#include <ocs2_core/cost/QuadraticStateCost.h>
#include <ocs2_core/cost/QuadraticStateInputCost.h>
#include <ocs2_core/initialization/DefaultInitializer.h>
#include <ocs2_core/penalties/penalties/SquaredHingePenalty.h>
#include <ocs2_core/soft_constraint/StateInputSoftBoxConstraint.h>
#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <ocs2_mpc/MPC_MRT_Interface.h>
#include <ocs2_oc/rollout/TimeTriggeredRollout.h>

namespace wheel_arm {
namespace {
using namespace ocs2;
constexpr int nx = State::RowsAtCompileTime, nu = Input::RowsAtCompileTime;
constexpr double horizon = .4;

// WheelBasedMobileManipulator model, linearized analytically. The physical
// wheel angles are cyclic and the stance servos are outside the OCP.
class Dynamics final : public SystemDynamicsBase {
   public:
    Dynamics* clone() const override { return new Dynamics(*this); }

    vector_t computeFlowMap(double, const vector_t& x, const vector_t& u, const PreComputation&) override {
        State dx;
        dx << u[0] * std::cos(x[2]), u[0] * std::sin(x[2]), u.tail<7>();
        return dx;
    }
    VectorFunctionLinearApproximation linearApproximation(double t, const vector_t& x, const vector_t& u, const PreComputation& pre) override {
        auto a = VectorFunctionLinearApproximation::Zero(nx, nx, nu);
        a.f = computeFlowMap(t, x, u, pre);
        a.dfdx(0, 2) = -a.f[1];
        a.dfdx(1, 2) = a.f[0];
        a.dfdu(0, 0) = std::cos(x[2]);
        a.dfdu(1, 0) = std::sin(x[2]);
        a.dfdu.bottomRightCorner<7, 7>().setIdentity();
        return a;
    }
};

// Optimize the tool in world coordinates. The rotation residual uses the
// three columns of SO(3), so there is no Euler-angle discontinuity.
class ToolCost final : public StateCost {
   public:
    explicit ToolCost(double weight) : weight_(weight) {}
    ToolCost* clone() const override { return new ToolCost(*this); }

    double getValue(double t, const vector_t& x, const TargetTrajectories& target, const PreComputation&) const override {
        const auto current = forward(x);
        const auto goal = forward(target.getDesiredState(t));
        return .5 * weight_ * ((current.p - goal.p).squaredNorm() + rotationWeight * (current.rotation - goal.rotation).squaredNorm());
    }
    ScalarFunctionQuadraticApproximation getQuadraticApproximation(double t, const vector_t& x, const TargetTrajectories& target, const PreComputation&) const override {
        const auto current = forward(x);
        const auto goal = forward(target.getDesiredState(t));
        auto result = ScalarFunctionQuadraticApproximation::Zero(nx);
        const auto J = current.jacobian.topRows<3>();
        const auto W = current.jacobian.bottomRows<3>();
        const Vec3 dp = current.p - goal.p;
        const Rot dR = current.rotation - goal.rotation;
        Vec3 angularGradient = Vec3::Zero();
        for (int j = 0; j < 3; ++j) angularGradient += current.rotation.col(j).cross(dR.col(j));
        result.f = .5 * weight_ * (dp.squaredNorm() + rotationWeight * dR.squaredNorm());
        result.dfdx = weight_ * (J.transpose() * dp + rotationWeight * W.transpose() * angularGradient);
        // Sum of squared derivatives of three orthonormal axes is 2 W^T W.
        result.dfdxx = weight_ * (J.transpose() * J + 2. * rotationWeight * W.transpose() * W);
        return result;
    }

   private:
    static constexpr double rotationWeight = .012;
    double weight_;
};

std::unique_ptr<StateInputSoftBoxConstraint> limits() {
    using Box = StateInputSoftBoxConstraint::BoxConstraint;
    std::vector<Box> angles(6), speeds(nu);
    auto set = [](Box& b, size_t i, double lo, double hi) {
        b.index = i;
        b.lowerBound = lo;
        b.upperBound = hi;
        b.penaltyPtr = std::make_unique<SquaredHingePenalty>(SquaredHingePenalty::Config(150., 0.));
    };
    for (int i = 0; i < 6; ++i) set(angles[i], i + 3, lower[i] + .025, upper[i] - .025);
    for (int i = 0; i < nu; ++i) set(speeds[i], i, -speedLimit[i], speedLimit[i]);
    return std::make_unique<StateInputSoftBoxConstraint>(std::move(angles), std::move(speeds));
}
}  // namespace

struct MobileMpc::Impl {
    std::unique_ptr<ocs2::GaussNewtonDDP_MPC> mpc;
    std::unique_ptr<ocs2::MPC_MRT_Interface> mrt;
    bool first = true;

    Impl() {
        using namespace ocs2;
        OptimalControlProblem problem;
        problem.dynamicsPtr = std::make_unique<Dynamics>();
        const State q = (State() << 90., 60., 65., 2., 2., 2., 2., 2., 2.).finished();
        const Input r = (Input() << 10., 3., 1.6, 1.6, 1.6, 1.6, .8, .8).finished();
        problem.costPtr->add("posture", std::make_unique<QuadraticStateInputCost>(q.asDiagonal(), r.asDiagonal()));
        problem.stateCostPtr->add("tool", std::make_unique<ToolCost>(2000.));
        problem.finalCostPtr->add("tool", std::make_unique<ToolCost>(160.));
        problem.finalCostPtr->add("posture", std::make_unique<QuadraticStateCost>((.08 * q).asDiagonal()));
        problem.softConstraintPtr->add("bounds", limits());

        mpc::Settings settings;
        settings.timeHorizon_ = horizon;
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
        mpc = std::make_unique<GaussNewtonDDP_MPC>(settings, ddp, TimeTriggeredRollout(*problem.dynamicsPtr, rollout), problem, DefaultInitializer(nu));
        mrt = std::make_unique<MPC_MRT_Interface>(*mpc);
    }
};

MobileMpc::MobileMpc() : impl_(std::make_unique<Impl>()) {}
MobileMpc::~MobileMpc() = default;
void MobileMpc::reset() { impl_->first = true; }

Input MobileMpc::solve(double time, const State& state, const std::function<State(double)>& reference) {
    ocs2::TargetTrajectories target;
    constexpr int n = 10;
    for (int i = 0; i <= n; ++i) {
        const double dt = i * (horizon / n);
        State x = reference(dt);
        if (!x.allFinite()) throw std::runtime_error("invalid reference");
        target.timeTrajectory.push_back(time + dt);
        target.stateTrajectory.push_back(x);
        target.inputTrajectory.push_back(Input::Zero());
    }

    auto& mrt = *impl_->mrt;
    if (impl_->first) {
        mrt.resetMpcNode(target);
        impl_->first = false;
    } else {
        mrt.getReferenceManager().setTargetTrajectories(std::move(target));
    }
    ocs2::SystemObservation obs;
    obs.time = time;
    obs.state = state;
    obs.input = Input::Zero();
    mrt.setCurrentObservation(obs);
    mrt.advanceMpc();
    if (!mrt.updatePolicy()) throw std::runtime_error("missing policy");
    ocs2::vector_t x, u;
    size_t mode;
    mrt.evaluatePolicy(time, state, x, u, mode);
    if (u.size() != nu || !u.allFinite() || !x.allFinite()) throw std::runtime_error("invalid policy");
    return u.cwiseMin(speedLimit).cwiseMax(-speedLimit);
}
}  // namespace wheel_arm

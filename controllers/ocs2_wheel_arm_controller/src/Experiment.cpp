#include "ocs2_wheel_arm_controller/Experiment.h"

#include <chrono>
#include <stdexcept>

namespace wheel_arm {
using Clock = std::chrono::steady_clock;

Experiment::Experiment(std::string mode, const Observation& initial) : command{Wheels::Zero(), initial.state.tail<6>()}, mode_(std::move(mode)) {
    if (mode_ == "push_only")
        probe_ = std::make_unique<MobileMpc>();
    else if (mode_ != "idle" && mode_ != "open" && mode_.rfind("cancel_", 0) != 0)
        throw std::invalid_argument("unknown trial");
}

// Reach the same handle, then push the vertical pad without depressing the lever.
void Experiment::pushOnly(const Observation& o) {
    const double t = o.time - probeStart_;
    if (t > 1.45 + kSeatSeconds + .5 || o.collision > .1 || o.force > kSeatForce || !valid(o) || finish_ < 25.) {
        if (finish_ == 25.) command.arm = o.state.tail<6>();
        command.wheels.setZero();
        phase = "halt";
        finish_ = std::min(finish_, o.time + 1.);
        return;
    }
    phase = "push_only";
    if (o.time + 1e-8 >= nextPlan_) {
        const auto before = Clock::now();
        auto trajectory = [&](double ahead) {
            const double a = t + ahead;
            return handlePose(o, 0., seatOffset(a - 1.45), .12 - .074 * smooth(a / 1.45));
        };
        probeVelocity_ = probe_->solve(o.time, o.state, trajectory);
        solveMs = std::chrono::duration<double, std::milli>(Clock::now() - before).count();
        nextPlan_ = o.time + kPeriod;
    }
    command = integrate(o, command, probeVelocity_, o.time - last_);
    last_ = o.time;
}

void Experiment::update(const Observation& o) {
    solveMs = 0.;
    if (o.time + 1e-8 < .5 || mode_ == "idle") return;
    if (!started_) {
        if (!task_.start(o)) throw std::runtime_error("start outside approach envelope");
        started_ = true;
    }
    if (probeStart_) return pushOnly(o);
    const std::string previous = phase;
    const double delay = phase == "approach" ? 2. : phase == "press" ? 1.85 : phase == "push" ? kSeatSeconds + 2.25 : .4;
    if (task_.running() && mode_ == "cancel_" + phase && o.time - entered_ >= delay) task_.cancel(o);

    const auto before = Clock::now();
    const auto plans = task_.plans();
    command = task_.update(o);
    if (task_.plans() != plans) solveMs = std::chrono::duration<double, std::milli>(Clock::now() - before).count();
    phase = name(task_.phase());
    if (phase != previous) entered_ = o.time;
    if (probe_ && task_.phase() == Phase::Press) {
        probeStart_ = o.time;
        last_ = o.time;
        phase = "push_only";
    } else if (!task_.running()) {
        finish_ = std::min(finish_, o.time + 1.);
    }
}

int Experiment::result() const {
    if (probe_) return phase == "halt" ? 0 : 2;
    if (mode_ == "idle") return 0;
    if (mode_ == "open") return task_.phase() == Phase::Done ? 0 : 1;
    return task_.phase() == Phase::Canceled ? 0 : 1;
}
}  // namespace wheel_arm

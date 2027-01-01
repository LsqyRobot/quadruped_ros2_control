#pragma once

#include "ocs2_wheel_arm_controller/MobileMpc.h"

namespace wheel_arm {
enum class Phase {
    Idle,
    Approach,
    Press,
    Push,
    Release,
    Settle,
    Done,
    Failed,
    Canceled
};
const char* name(Phase phase);
bool valid(const Observation& o);
double smooth(double fraction);
constexpr double kSeatSeconds = 3.10;
constexpr double kSeatForce = 14.5;
double seatOffset(double elapsed);
State handlePose(const Observation& o, double angle, double normal, double vertical);
Command integrate(const Observation& o, const Command& previous, const Input& velocity, double seconds);

class DoorTask {
   public:
    bool start(const Observation& o);
    Command update(const Observation& o);
    void cancel(const Observation& o);
    Phase phase() const { return phase_; }
    bool running() const { return phase_ >= Phase::Approach && phase_ <= Phase::Settle; }
    const std::string& reason() const { return reason_; }
    const Command& command() const { return command_; }
    double elapsed() const { return last_ - start_; }
    size_t plans() const { return plans_; }

   private:
    void enter(Phase phase, const Observation& o);
    Command stop(const Observation& o, Phase phase, const std::string& reason);
    State reference(const Observation& o, double ahead) const;

    MobileMpc mpc_;
    Phase phase_ = Phase::Idle;
    std::string reason_;
    State initial_ = State::Zero();
    Wheels initialWheels_ = Wheels::Zero();
    Command command_;
    Input velocity_ = Input::Zero();
    double start_ = 0, last_ = 0, began_ = 0, nextPlan_ = 0, stable_ = 0;
    double pushAngle_ = 0, lastProgress_ = 0, bestAngle_ = 0;
    bool pressed_ = false, pushed_ = false;
    size_t plans_ = 0;
};
}  // namespace wheel_arm

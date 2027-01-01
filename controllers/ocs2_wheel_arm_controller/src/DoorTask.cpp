#include "ocs2_wheel_arm_controller/DoorTask.h"

#include <algorithm>
#include <stdexcept>

namespace wheel_arm {
namespace {
constexpr double approachTime = 4.5, pressTime = 2.1, pushTime = kSeatSeconds + 6., releaseTime = 1.8;
constexpr double above = .120, depressed = -.031, targetAngle = 66 * kDegree;
}  // namespace

const char* name(Phase phase) {
    static constexpr const char* phases[] = {"idle", "approach", "press", "push", "release", "settle", "done", "failed", "canceled"};
    return phases[static_cast<int>(phase)];
}

bool valid(const Observation& o) {
    for (auto value : {o.time, o.z, o.pitch, o.roll, o.speed, o.door, o.lever, o.force, o.collision, o.hingeX, o.hingeY, o.handleZ})
        if (!std::isfinite(value)) return false;
    if (o.time < 0. || o.speed < 0. || o.door < -.05 || o.door > 1.60 || o.lever < -.05 || o.lever > .66) return false;
    if (!std::all_of(o.stance.begin(), o.stance.end(), [](double x) { return std::isfinite(x); })) return false;
    return o.state.allFinite() && o.wheel.allFinite() && o.z > .30 && o.z < .50 && std::acos(std::clamp(std::cos(o.roll) * std::cos(o.pitch), -1., 1.)) <= 10 * kDegree &&
           (o.state.tail<6>().array() >= lower.array() - .02).all() && (o.state.tail<6>().array() <= upper.array() + .02).all() && o.force >= 0. && o.collision >= 0.;
}

double smooth(double fraction) {
    const double t = std::clamp(fraction, 0., 1.);
    return t * t * (3. - 2. * t);
}

// Most of the horizontal clearance is free travel. Slow down before the
// remaining millimetres where the pad touches the lever and the bolt seats.
double seatOffset(double elapsed) { return .018 * smooth(elapsed / .85) + .014 * smooth((elapsed - .85) / (kSeatSeconds - .85)); }

// Pick a reachable elbow-up posture on the door arc. Compensate the current
// height, roll and pitch, which the planar prediction model does not integrate.
State handlePose(const Observation& o, double angle, double normal, double vertical) {
    const Vec3 base{o.state[0], o.state[1], o.z};
    const Rot tilt = yawRotation(o.state[2]) * Eigen::AngleAxisd(o.pitch, Vec3::UnitY()) * Eigen::AngleAxisd(o.roll, Vec3::UnitX()) * yawRotation(-o.state[2]);
    const Vec3 tool = Vec3(o.hingeX, o.hingeY, o.handleZ + vertical) + yawRotation(angle) * Vec3(-.102 + normal, -.68, 0.);
    // At an open door, keep the chassis near the centre of the doorway.
    const double chassisX = o.hingeX - .67 + .68 * std::sin(angle) + .102 * (1. - std::cos(angle));
    const Vec3 anchor{chassisX, 0., o.z};
    const Vec3 wrist = tilt.transpose() * (tool - base - yawRotation(angle) * Vec3(kReach, 0., -kDrop)) + base - anchor - Vec3(kMountX, 0., kMountZ);
    const double radius = std::hypot(wrist.x(), wrist.y());
    const double cosine = (wrist.squaredNorm() - kUpper * kUpper - kFore * kFore) / (2. * kUpper * kFore);
    if (std::abs(cosine) > 1.) throw std::domain_error("handle out of reach");
    const double pan = std::atan2(wrist.y(), wrist.x());
    const double elbow = -std::acos(cosine);
    const double shoulder = std::atan2(wrist.z(), radius) - std::atan2(kFore * std::sin(elbow), kUpper + kFore * cosine);
    State target;
    target << chassisX, 0., 0., pan, shoulder, elbow, -shoulder - elbow, angle - pan, 0.;
    return target;
}

Command integrate(const Observation& o, const Command& previous, const Input& velocity, double seconds) {
    if (!velocity.allFinite() || !std::isfinite(seconds) || seconds <= 0. || seconds > .05) throw std::domain_error("invalid velocity or period");
    const Input v = velocity.cwiseMin(speedLimit).cwiseMax(-speedLimit);
    Command cmd;
    cmd.wheels = differential(v[0], v[1]);
    // Do not accumulate an unbounded position error against an obstacle.
    const Arm error = previous.arm - o.state.tail<6>();
    const Arm step = (seconds * v.tail<6>()).cwiseMax((-error - Arm::Constant(.035)).cwiseMin(Arm::Zero())).cwiseMin((-error + Arm::Constant(.035)).cwiseMax(Arm::Zero()));
    cmd.arm = (previous.arm + step).cwiseMin(upper).cwiseMax(lower);
    return cmd;
}

bool DoorTask::start(const Observation& o) {
    if (running() || !valid(o) || std::abs(o.door) > 2 * kDegree || std::abs(o.lever) > 5 * kDegree || std::abs(o.state[1]) > .12 || std::abs(o.state[2]) > .12 || o.hingeX - o.state[0] < 1.25 ||
        o.hingeX - o.state[0] > 1.85 || o.speed > .03 || o.force > .1 || o.collision > .1)
        return false;
    start_ = last_ = nextPlan_ = o.time;
    initial_ = o.state;
    initialWheels_ = o.wheel;
    command_ = {Wheels::Zero(), o.state.tail<6>()};
    velocity_.setZero();
    pressed_ = pushed_ = false;
    plans_ = 0;
    reason_.clear();
    mpc_.reset();
    enter(Phase::Approach, o);
    return true;
}

void DoorTask::enter(Phase phase, const Observation& o) {
    began_ = o.time;
    phase_ = phase;
    stable_ = 0.;
    if (phase == Phase::Push) {
        bestAngle_ = o.door;
        lastProgress_ = o.time;
    }
    if (phase == Phase::Release) pushAngle_ = o.door;
    if (phase == Phase::Settle) command_.wheels.setZero();
}

Command DoorTask::stop(const Observation& o, Phase phase, const std::string& reason) {
    phase_ = phase;
    reason_ = reason;
    command_.wheels.setZero();
    if (o.state.tail<6>().allFinite()) command_.arm = o.state.tail<6>().cwiseMax(lower).cwiseMin(upper);
    return command_;
}

void DoorTask::cancel(const Observation& o) {
    if (running()) stop(o, Phase::Canceled, "canceled");
}

State DoorTask::reference(const Observation& o, double ahead) const {
    const double t = o.time - began_ + ahead;
    switch (phase_) {
        case Phase::Approach:
            return initial_ + smooth(t / approachTime) * (handlePose(o, 0., 0., above) - initial_);
        case Phase::Press:
            return handlePose(o, o.door, 0., above + (.032 - above) * smooth(t / 1.25) + (depressed - .032) * smooth((t - 1.25) / (pressTime - 1.25)));
        case Phase::Push: {
            // Seat the pad slowly. A blocked bolt should stop the trial
            // before building momentum against the keeper.
            const double test = seatOffset(t) / .68;
            const double swing = smooth((t - kSeatSeconds) / (pushTime - kSeatSeconds));
            const double a = std::min(test + (targetAngle - .032 / .68) * swing, o.door + .035 + .30 * ahead);
            return handlePose(o, a, .025 * smooth((t - kSeatSeconds) / .8), depressed);
        }
        case Phase::Release:
            return handlePose(o, pushAngle_, .025 - .120 * smooth(t / releaseTime), depressed + (above - depressed) * smooth(t / releaseTime));
        default:
            throw std::logic_error("inactive trajectory");
    }
}

Command DoorTask::update(const Observation& o) {
    if (!running()) return command_;
    if (!valid(o) || o.time < last_ || (plans_ && o.time == last_) || o.time - last_ > .05) return stop(o, Phase::Failed, "invalid observation or clock");
    const double dt = o.time - last_;
    last_ = o.time;
    if (o.collision > .1 || o.force > kMaxContact || (phase_ == Phase::Push && o.door < .01 && o.force > kSeatForce)) return stop(o, Phase::Failed, "collision or overload");
    if (elapsed() > 24.) return stop(o, Phase::Failed, "deadline exceeded");
    if (!pressed_ && o.door >= 3 * kDegree) return stop(o, Phase::Failed, "unexpected opening");
    const double t = o.time - began_;
    try {
        switch (phase_) {
            case Phase::Approach:
                if (t > approachTime + 1.5) return stop(o, Phase::Failed, "approach timeout");
                if (t >= approachTime && (forward(o.state).p - forward(reference(o, 0.)).p).norm() < .015 && o.speed < .035) {
                    if (o.state[0] - initial_[0] < .5 || kRadius * (o.wheel - initialWheels_).minCoeff() < .25) return stop(o, Phase::Failed, "wheel motion not confirmed");
                    enter(Phase::Press, o);
                }
                break;
            case Phase::Press:
                if (o.force > .5 && o.lever > 18 * kDegree && (o.state - initial_).tail<6>().norm() > .1) pressed_ = true;
                if (t > pressTime + 1.) return stop(o, Phase::Failed, "handle not depressed");
                if (t >= pressTime && pressed_ && o.lever > .39 && o.force > .5) enter(Phase::Push, o);
                break;
            case Phase::Push:
                if (o.door > bestAngle_ + .01) {
                    bestAngle_ = o.door;
                    lastProgress_ = o.time;
                }
                if (o.time - lastProgress_ > kSeatSeconds + .15 || t > pushTime + 2.) return stop(o, Phase::Failed, "door blocked");
                if (o.door > 45 * kDegree && o.force > .5) pushed_ = true;
                if (o.door >= 64 * kDegree) {
                    if (!pushed_) return stop(o, Phase::Failed, "push contact not confirmed");
                    enter(Phase::Release, o);
                }
                break;
            case Phase::Release:
                if (t >= releaseTime) enter(Phase::Settle, o);
                break;
            case Phase::Settle:
                if (t > 4.) return stop(o, Phase::Failed, "release or stop not confirmed");
                if (o.door < 60 * kDegree || std::abs(o.lever) > 5 * kDegree || o.speed >= .03 || o.force > .1 || forward(o.state).p.z() + o.z < o.handleZ + .06)
                    stable_ = 0.;
                else if (!stable_)
                    stable_ = o.time;
                else if (o.time - stable_ >= 1.)
                    return stop(o, Phase::Done, "door open and tool clear");
                break;
            default:
                break;
        }

        if (phase_ != Phase::Settle && o.time + 1e-8 >= nextPlan_) {
            velocity_ = mpc_.solve(o.time, o.state, [&](double ahead) { return reference(o, ahead); });
            nextPlan_ = o.time + kPeriod;
            ++plans_;
        }
        // Interpolate the arm command at the measured servo rate. A single
        // 20 ms position jump can deliver a large impulse at first contact.
        if (phase_ != Phase::Settle && dt > 0.) command_ = integrate(o, command_, velocity_, dt);
    } catch (const std::exception& e) {
        return stop(o, Phase::Failed, e.what());
    }
    return command_;
}
}  // namespace wheel_arm

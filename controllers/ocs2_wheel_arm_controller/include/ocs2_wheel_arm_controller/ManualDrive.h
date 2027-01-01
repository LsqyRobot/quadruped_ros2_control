#pragma once

#include <algorithm>

#include "ocs2_wheel_arm_controller/Model.h"

namespace wheel_arm {
// Four fixed wheels scrub laterally in a turn. For manual Twist tracking
// compensate that slip using measured yaw and forward displacement. The MPC
// has its own feedback and keeps the nominal differential drive map.
class ManualDrive {
   public:
    void reset() {
        target_ = 0.;
        distanceError_ = headingError_ = rate_ = 0.;
    }

    Wheels wheels(const State& state, double speed, double yawRate, double dt) {
        if (!state.allFinite() || !std::isfinite(speed) || !std::isfinite(yawRate) || !std::isfinite(dt) || dt <= 0. || dt > .05) {
            reset();
            return Wheels::Zero();
        }
        speed = std::clamp(speed, -.25, .25);
        yawRate = std::clamp(yawRate, -.45, .45);
        if (yawRate == 0.) {
            reset();
            return differential(speed, 0.);
        }
        if (target_ * yawRate <= 0.) {
            reset();
            previous_ = state.head<3>();
        }
        // Ramp into a turn at 3 rad/s². Releasing the key always bypasses the ramp.
        target_ += std::clamp(yawRate - target_, -3. * dt, 3. * dt);
        const double yaw = state[2];
        const double turn = std::remainder(yaw - previous_[2], 2. * M_PI);
        const double travel = (state[0] - previous_[0]) * std::cos(yaw) + (state[1] - previous_[1]) * std::sin(yaw);
        previous_ = state.head<3>();
        // Bounded tracking errors, in metres and radians. Filter measured
        // rate over 8 ms to damp the onset of tire slip.
        rate_ += dt / (.008 + dt) * (turn / dt - rate_);
        distanceError_ = std::clamp(distanceError_ + speed * dt - travel, -.010, .010);
        headingError_ = std::clamp(headingError_ + target_ * dt - turn, -.06, .06);
        // The four contact patches also resist very slow turns. Increase
        // the slope below 0.12 rad/s, keeping the map continuous at zero.
        const double slope = 1.44 / std::clamp(std::abs(yawRate), .018, .12);
        const double feedforward = 7. * target_ + 1.5 * std::tanh(slope * target_);
        const double split = std::clamp(feedforward + 50. * headingError_ + 4. * (target_ - rate_), -6., 6.);
        const double mean = (speed + 14. * distanceError_) / kRadius;
        const double left = std::clamp(mean - split, -7., 7.);
        const double right = std::clamp(mean + split, -7., 7.);
        return {left, right, left, right};
    }

   private:
    Vec3 previous_ = Vec3::Zero();
    double target_ = 0., distanceError_ = 0., headingError_ = 0., rate_ = 0.;
};
}  // namespace wheel_arm

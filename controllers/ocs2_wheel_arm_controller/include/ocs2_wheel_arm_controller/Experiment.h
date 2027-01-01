#pragma once

#include "ocs2_wheel_arm_controller/DoorTask.h"

namespace wheel_arm {
// The negative control and injected cancellations are offline experiments.
// Both simulators use the same triggers. The ROS plugin only exposes DoorTask.
class Experiment {
   public:
    Experiment(std::string mode, const Observation& initial);
    void update(const Observation& o);
    bool finished(double time) const { return time > finish_ + 1e-8; }
    int result() const;
    const std::string& reason() const { return task_.reason(); }
    Command command;
    std::string phase = "idle";
    double solveMs = 0.;

   private:
    void pushOnly(const Observation& o);
    const std::string mode_;
    DoorTask task_;
    std::unique_ptr<MobileMpc> probe_;
    double entered_ = 0., probeStart_ = 0., nextPlan_ = 0., finish_ = 25.;
    Input probeVelocity_ = Input::Zero();
    double last_ = 0.;
    bool started_ = false;
};
}  // namespace wheel_arm

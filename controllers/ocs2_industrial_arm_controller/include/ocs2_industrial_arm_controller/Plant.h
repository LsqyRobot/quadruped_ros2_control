#pragma once

#include "ocs2_industrial_arm_controller/Arm.h"

namespace industrial_arm {
struct Measurement {
    double time;
    Joint q, v, tau;
    Pose tcp;
    int contacts;
};

struct Step {
    Measurement state;
    Joint peakVelocity = Joint::Zero(), peakTorque = Joint::Zero();
    double margin = 1.e6;
    int contacts = 0, clipped = 0;
};

class Plant {
   public:
    Plant(const std::string& scene, const Model& robot, const Joint& home);
    ~Plant();
    Measurement read() const;
    Measurement probe(const Joint& q) const;
    Dynamics dynamics() const;
    void brake();
    Step step(const Joint& rate, const Joint& disturbance);
    Joint effort() const;

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace industrial_arm

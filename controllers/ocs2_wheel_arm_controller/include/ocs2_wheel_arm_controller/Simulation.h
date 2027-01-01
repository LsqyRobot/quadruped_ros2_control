#pragma once

#include <mujoco/mujoco.h>

#include <memory>

#include "ocs2_wheel_arm_controller/Model.h"

namespace wheel_arm {
// One physics step per call. Neither the task nor the optimizer owns mjData.
class Simulation {
   public:
    explicit Simulation(const std::string& scene);
    void read(Observation& o) const;
    Observation read() const {
        Observation o;
        read(o);
        return o;
    }
    void step(const Command& command);
    const mjModel& model() const { return *model_; }
    const mjData& data() const { return *data_; }
    Vec3 tool() const;
    double reaction() const { return reaction_; }
    double maxEffortRatio() const;
    double maxPenetration() const { return penetration_; }

   private:
    int id(mjtObj type, const std::string& name) const;
    int motor(const std::string& name) const;
    double position(int motorId) const;
    void contacts();

    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
    int base_, door_, handle_, hinge_, lever_, finger_, palm_, tool_, keeper_, bolt_, grip_, floor_;
    std::array<int, 4> wheels_, tires_;
    std::vector<int> stance_;
    std::array<int, 6> arm_;
    double force_ = 0, collision_ = 0, reaction_ = 0, penetration_ = 0;
};
}  // namespace wheel_arm

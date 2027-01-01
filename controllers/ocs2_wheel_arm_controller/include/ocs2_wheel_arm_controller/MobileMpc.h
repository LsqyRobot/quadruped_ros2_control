#pragma once

#include <functional>
#include <memory>

#include "ocs2_wheel_arm_controller/Model.h"

namespace wheel_arm {
class MobileMpc {
   public:
    MobileMpc();
    ~MobileMpc();
    Input solve(double time, const State& state, const std::function<State(double)>& reference);
    void reset();

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace wheel_arm

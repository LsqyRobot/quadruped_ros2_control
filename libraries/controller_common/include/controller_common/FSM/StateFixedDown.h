//
// Created by tlab-uav on 24-9-11.
//

#ifndef STATEFIXEDDOWN_H
#define STATEFIXEDDOWN_H

#include "FSMState.h"

class StateFixedDown final : public FSMState
{
public:
    // allow_stand_transition=false: command 2 after the dwell stays in FIXEDDOWN
    // (used by the 3-state RL controller, which has no FIXEDSTAND state).
    explicit StateFixedDown(CtrlInterfaces& ctrl_interfaces,
                            const std::vector<double>& target_pos,
                            double kp,
                            double kd,
                            bool allow_stand_transition = true
    );

    void enter() override;

    void run(const rclcpp::Time& time,
             const rclcpp::Duration& period) override;

    void exit() override;

    FSMStateName checkChange() override;

private:
    double target_pos_[12] = {};
    double start_pos_[12] = {};

    double kp_, kd_;

    double duration_ = 600; // steps
    double percent_ = 0; //%
    double phase = 0.0;
    bool allow_stand_transition_ = true;
};


#endif //STATEFIXEDDOWN_H

//
// StateRL — the only model-driven FSM state in v0.0.6.
//
// The FSM has three states: PASSIVE / FIXEDDOWN / RL.  The old FIXEDSTAND
// state is gone.  RL owns two internal phases:
//   STAND_UP   : run the model-based getup policy (policy slot `stand`)
//   LOCOMOTION : run the main motion model (policy slot `rl`, currently walk_natural;
//                replacing that slot replaces the locomotion policy)
// Starting stand-up (via the StandUp action or automatic fall recovery) enters
// RL in STAND_UP; once the stand-up stability gate holds, the state switches
// its phase to LOCOMOTION without an FSM transition.  command 1/2 still leave
// RL to PASSIVE / FIXEDDOWN.
//

#ifndef STATERL_H
#define STATERL_H

#include <memory>
#include <string>

#include "rl_quadruped_controller/FSM/PolicyState.h"

class StateRL final : public FSMState {
   public:
    StateRL(CtrlInterfaces& ctrl_interfaces, CtrlComponent& ctrl_component);

    void enter() override;

    void run(const rclcpp::Time& time, const rclcpp::Duration& period) override;

    void exit() override;

    FSMStateName checkChange() override;

    // Set by the controller before an FSM transition into RL when the stand-up
    // phase should run first (StandUp action / fall recovery).
    void requestStandUpOnEnter();

    [[nodiscard]] bool hasStandUpModel() const;
    [[nodiscard]] bool phaseIsStandUp() const;
    [[nodiscard]] bool phaseIsLocomotion() const;
    [[nodiscard]] std::string phaseName() const;
    [[nodiscard]] PolicyState::StandGateStatus standGateStatus() const;

   private:
    enum class Phase {
        STAND_UP,
        LOCOMOTION,
    };

    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
    std::unique_ptr<PolicyState> stand_up_;
    std::unique_ptr<PolicyState> locomotion_;
    Phase phase_{Phase::LOCOMOTION};
    bool phase_active_{false};
    bool start_with_stand_up_{false};
};

#endif  // STATERL_H

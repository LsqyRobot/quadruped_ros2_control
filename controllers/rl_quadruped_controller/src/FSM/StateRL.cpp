//
// StateRL — composite RL state: internal stand_up -> locomotion phases.
//

#include "rl_quadruped_controller/FSM/StateRL.h"

#include <rclcpp/logging.hpp>
#include <stdexcept>
#include <utility>

StateRL::StateRL(CtrlInterfaces& ctrl_interfaces, CtrlComponent& ctrl_component) : FSMState(FSMStateName::RL, "rl", ctrl_interfaces), node_(ctrl_component.node_) {
    if (!ctrl_component.model_manager_) {
        throw std::runtime_error("StateRL: model_manager is null");
    }

    // Main locomotion model: replaceable through policy_models.rl.folder; after a
    // successful stand-up the RL phase always hands over to this slot.
    locomotion_ = std::make_unique<PolicyState>(ctrl_interfaces_, ctrl_component, FSMStateName::RL, "rl", "rl", rl_quadruped_controller::PolicyTransition::RL);

    if (ctrl_component.model_manager_->hasSlot("stand")) {
        stand_up_ = std::make_unique<PolicyState>(ctrl_interfaces_, ctrl_component, FSMStateName::RL, "rl (stand_up)", "stand", rl_quadruped_controller::PolicyTransition::STAND_UP);
        RCLCPP_INFO(node_->get_logger(),
                    "FSM RL state: composite phases -> stand_up (slot 'stand') -> locomotion (slot 'rl'); "
                    "no FIXEDSTAND FSM state");
    } else {
        RCLCPP_WARN(node_->get_logger(),
                    "FSM RL state: no 'stand' policy slot configured; stand_up phase, StandUp action and "
                    "fall recovery are unavailable (only the main locomotion model exists)");
    }
}

void StateRL::requestStandUpOnEnter() { start_with_stand_up_ = true; }

bool StateRL::hasStandUpModel() const { return static_cast<bool>(stand_up_); }

bool StateRL::phaseIsStandUp() const { return phase_active_ && phase_ == Phase::STAND_UP; }

bool StateRL::phaseIsLocomotion() const { return phase_active_ && phase_ == Phase::LOCOMOTION; }

std::string StateRL::phaseName() const { return phase_ == Phase::STAND_UP ? "stand_up" : "locomotion"; }

PolicyState::StandGateStatus StateRL::standGateStatus() const {
    if (!stand_up_) {
        return PolicyState::StandGateStatus{};
    }
    return stand_up_->standGateStatus();
}

void StateRL::enter() {
    const bool want_stand_up = start_with_stand_up_ && stand_up_;
    if (start_with_stand_up_ && !stand_up_) {
        RCLCPP_WARN(node_->get_logger(),
                    "RL entered with a stand_up request, but no 'stand' policy slot is configured; "
                    "starting locomotion directly");
    }
    start_with_stand_up_ = false;

    phase_ = want_stand_up ? Phase::STAND_UP : Phase::LOCOMOTION;
    phase_active_ = true;

    if (phase_ == Phase::STAND_UP) {
        // Safety: do not carry stale velocity commands or a mode command into the
        // stand-up phase (important after a fall detected while walking).
        ctrl_interfaces_.control_inputs_.command = 0;
        zeroControlTwist(ctrl_interfaces_.control_inputs_);
        stand_up_->enter();
        RCLCPP_INFO(node_->get_logger(), "RL phase -> stand_up (slot 'stand'; waiting for stand-up stability gate)");
    } else {
        locomotion_->enter();
        RCLCPP_INFO(node_->get_logger(), "RL phase -> locomotion (slot 'rl'; main motion model)");
    }
}

void StateRL::run(const rclcpp::Time& time, const rclcpp::Duration& period) {
    if (!phase_active_) {
        return;
    }

    if (phase_ == Phase::STAND_UP) {
        stand_up_->run(time, period);
        const auto status = stand_up_->standGateStatus();
        if (status.enabled && status.satisfied) {
            RCLCPP_INFO(node_->get_logger(),
                        "Stand-up stable (gravity_z=%.3f, joint_error=%.3f rad): RL phase stand_up -> "
                        "locomotion (main motion model slot 'rl')",
                        status.gravity_z, status.joint_error);
            stand_up_->exit();
            phase_ = Phase::LOCOMOTION;
            locomotion_->enter();
            // Start the main model on the same controller tick; it runs with zero
            // velocity commands until a new /control_input arrives.
            locomotion_->run(time, period);
        }
    } else {
        locomotion_->run(time, period);
    }
}

void StateRL::exit() {
    if (phase_active_) {
        if (phase_ == Phase::STAND_UP && stand_up_) {
            stand_up_->exit();
        } else {
            locomotion_->exit();
        }
        phase_active_ = false;
    }
    start_with_stand_up_ = false;
}

FSMStateName StateRL::checkChange() {
    // Both phases use the RL command map: command 1 -> PASSIVE, 2 -> FIXEDDOWN,
    // any other command (0/3/...) -> stay RL.  Fall detection is handled by the
    // controller only in the LOCOMOTION phase.
    return rl_quadruped_controller::policyCommandTarget(rl_quadruped_controller::PolicyTransition::RL, ctrl_interfaces_.control_inputs_.command);
}

//
// FSM transition policy for the model-driven RL controller.
//
// The RL controller has three FSM states: PASSIVE / FIXEDDOWN / RL.
// RL has two internal phases owned by StateRL (not separate FSM states):
//   - stand_up    : the model-based getup phase (policy slot `stand`)
//   - locomotion  : the main motion model (policy slot `rl`, currently walk_natural)
// The stand-up phase starts from the StandUp action or automatic fall recovery
// and automatically switches to locomotion when the stand-up gate holds.
//
// FSM command map (only two commands still change FSM state):
//   RL   : command 1 -> PASSIVE, command 2 -> FIXEDDOWN, default -> RL
//   DOWN : command 1 -> PASSIVE, default -> FIXEDDOWN
// STAND_UP is an internal RL phase; StateRL owns its command handling
// (command 1/2 leave RL as usual), so there is no FIXEDSTAND target here.
//

#ifndef RL_QUADRUPED_CONTROLLER__FSM__POLICY_TRANSITION_H_
#define RL_QUADRUPED_CONTROLLER__FSM__POLICY_TRANSITION_H_

#include <controller_common/common/enumClass.h>

namespace rl_quadruped_controller {
enum class PolicyTransition {
    RL,
    DOWN,
    STAND_UP,  // internal StateRL phase only; never an FSM transition target
};

inline FSMStateName policyCommandTarget(const PolicyTransition transition, const int command) {
    switch (transition) {
        case PolicyTransition::RL:
            switch (command) {
                case 1:
                    return FSMStateName::PASSIVE;
                case 2:
                    return FSMStateName::FIXEDDOWN;
                default:
                    return FSMStateName::RL;
            }
        case PolicyTransition::DOWN:
            return command == 1 ? FSMStateName::PASSIVE : FSMStateName::FIXEDDOWN;
        case PolicyTransition::STAND_UP:
            // Internal stand-up phase: never called for FSM changes (StateRL wraps it
            // and uses the RL mapping above). Return RL so an accidental call cannot
            // produce a non-existent FIXEDSTAND target.
            return FSMStateName::RL;
    }
    return FSMStateName::INVALID;
}
}  // namespace rl_quadruped_controller

#endif  // RL_QUADRUPED_CONTROLLER__FSM__POLICY_TRANSITION_H_

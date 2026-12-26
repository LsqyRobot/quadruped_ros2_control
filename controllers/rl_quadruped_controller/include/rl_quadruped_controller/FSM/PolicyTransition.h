//
// FSM transition policy for model-driven states.
//
// RL:    command 1 -> PASSIVE, 2 -> FIXEDDOWN, default -> RL
// STAND: command 1 -> PASSIVE, 2 -> FIXEDDOWN, 3 -> RL, default -> FIXEDSTAND
// DOWN:  command 1 -> PASSIVE, 2 -> FIXEDSTAND, default -> FIXEDDOWN
//
// STAND/DOWN also require the state to have been active for a minimum dwell time
// (see PolicyState) before transitions are accepted, mirroring the old PD states.
//

#ifndef RL_QUADRUPED_CONTROLLER__FSM__POLICY_TRANSITION_H_
#define RL_QUADRUPED_CONTROLLER__FSM__POLICY_TRANSITION_H_

#include <controller_common/common/enumClass.h>

namespace rl_quadruped_controller
{
enum class PolicyTransition
{
  RL,
  STAND,
  DOWN,
};

inline FSMStateName policyCommandTarget(const PolicyTransition transition, const int command)
{
  switch (transition)
  {
    case PolicyTransition::RL:
      switch (command)
      {
        case 1: return FSMStateName::PASSIVE;
        case 2: return FSMStateName::FIXEDDOWN;
        default: return FSMStateName::RL;
      }
    case PolicyTransition::STAND:
      switch (command)
      {
        case 1: return FSMStateName::PASSIVE;
        case 2: return FSMStateName::FIXEDDOWN;
        case 3: return FSMStateName::RL;
        default: return FSMStateName::FIXEDSTAND;
      }
    case PolicyTransition::DOWN:
      switch (command)
      {
        case 1: return FSMStateName::PASSIVE;
        case 2: return FSMStateName::FIXEDSTAND;
        default: return FSMStateName::FIXEDDOWN;
      }
  }
  return FSMStateName::INVALID;
}
}  // namespace rl_quadruped_controller

#endif  // RL_QUADRUPED_CONTROLLER__FSM__POLICY_TRANSITION_H_

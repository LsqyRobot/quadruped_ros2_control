//
// v0.0.3: RL state with decoupled 500 Hz proprioceptive observation, fixed
// 50 Hz sampler/inference and backend-agnostic inference.
// v0.0.4: policy models are eagerly loaded from robot_control.yaml `policy_models`
// slots; StateRL binds the `rl` slot. Stand/down can use PolicyState directly
// with the `stand`/`down` slots.
//

#ifndef STATERL_H
#define STATERL_H

#include "rl_quadruped_controller/FSM/PolicyState.h"

class StateRL final : public PolicyState
{
public:
  StateRL(CtrlInterfaces& ctrl_interfaces, CtrlComponent& ctrl_component)
    : PolicyState(ctrl_interfaces, ctrl_component, FSMStateName::RL, "rl", "rl",
                  rl_quadruped_controller::PolicyTransition::RL)
  {
  }
};

#endif  // STATERL_H

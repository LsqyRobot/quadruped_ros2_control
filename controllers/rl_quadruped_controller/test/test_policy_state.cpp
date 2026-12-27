// Tests for the command -> FSM target mapping used by model-driven states.
// v0.0.6: the RL controller FSM has only PASSIVE / FIXEDDOWN / RL; stand_up is
// an internal StateRL phase, not a FIXEDSTAND target.
#include <gtest/gtest.h>

#include "rl_quadruped_controller/FSM/PolicyTransition.h"

namespace
{
using rl_quadruped_controller::PolicyTransition;
using rl_quadruped_controller::policyCommandTarget;

TEST(PolicyTransition, RLMappings)
{
  EXPECT_EQ(policyCommandTarget(PolicyTransition::RL, 0), FSMStateName::RL);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::RL, 3), FSMStateName::RL);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::RL, 1), FSMStateName::PASSIVE);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::RL, 2), FSMStateName::FIXEDDOWN);
}

TEST(PolicyTransition, StandUpIsInternalPhase)
{
  // STAND_UP is not an FSM transition target. StateRL wraps the stand-up
  // runner and owns the stand_up -> locomotion phase switch, so the mapping
  // must never produce FIXEDSTAND.
  EXPECT_EQ(policyCommandTarget(PolicyTransition::STAND_UP, 0), FSMStateName::RL);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::STAND_UP, 1), FSMStateName::RL);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::STAND_UP, 2), FSMStateName::RL);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::STAND_UP, 3), FSMStateName::RL);
}

TEST(PolicyTransition, DownMappings)
{
  EXPECT_EQ(policyCommandTarget(PolicyTransition::DOWN, 0), FSMStateName::FIXEDDOWN);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::DOWN, 3), FSMStateName::FIXEDDOWN);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::DOWN, 1), FSMStateName::PASSIVE);
  // FIXEDSTAND no longer exists in the RL FSM; command 2 stays in FIXEDDOWN.
  EXPECT_EQ(policyCommandTarget(PolicyTransition::DOWN, 2), FSMStateName::FIXEDDOWN);
}

TEST(PolicyTransition, NoFixedStandTarget)
{
  for (const auto transition :
       {PolicyTransition::RL, PolicyTransition::DOWN, PolicyTransition::STAND_UP})
  {
    for (int command = 0; command <= 5; ++command)
    {
      EXPECT_NE(policyCommandTarget(transition, command), FSMStateName::FIXEDSTAND)
        << "transition=" << static_cast<int>(transition) << " command=" << command;
    }
  }
}

}  // namespace

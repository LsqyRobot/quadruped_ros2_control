// Tests for the command -> FSM target mapping used by model-driven states.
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

TEST(PolicyTransition, StandMappings)
{
  EXPECT_EQ(policyCommandTarget(PolicyTransition::STAND, 0), FSMStateName::FIXEDSTAND);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::STAND, 1), FSMStateName::PASSIVE);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::STAND, 2), FSMStateName::FIXEDDOWN);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::STAND, 3), FSMStateName::RL);
}

TEST(PolicyTransition, DownMappings)
{
  EXPECT_EQ(policyCommandTarget(PolicyTransition::DOWN, 0), FSMStateName::FIXEDDOWN);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::DOWN, 3), FSMStateName::FIXEDDOWN);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::DOWN, 1), FSMStateName::PASSIVE);
  EXPECT_EQ(policyCommandTarget(PolicyTransition::DOWN, 2), FSMStateName::FIXEDSTAND);
}

}  // namespace

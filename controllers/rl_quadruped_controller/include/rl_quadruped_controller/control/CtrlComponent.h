//
// Shared context passed from the RL controller to its FSM states.
// The model manager is owned by the controller and can be shared by future
// policy-driven states (e.g. model-based stand / lie-down) as well as StateRL.
//

#ifndef CtrlComponent_H
#define CtrlComponent_H

#include <memory>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace rl_quadruped_controller
{
class RLModelManager;
}

struct CtrlComponent
{
    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
    std::shared_ptr<rl_quadruped_controller::RLModelManager> model_manager_;

    CtrlComponent() = default;
};

#endif  // CtrlComponent_H

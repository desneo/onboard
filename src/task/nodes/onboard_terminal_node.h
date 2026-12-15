#pragma once

#include <string>

#include "task/nodes/flight_action_node.h"
#include "task/nodes/onboard_terminal_controller.h"
#include "task/suicide_task_context.h"

namespace plane::task {

/// 机载末制导行为树节点：在 midcourse_onboard_terminal 模式下承接中制导交班并运行 50 Hz 末端加速度闭环。
class OnboardTerminalNode final : public FlightActionNode {
   public:
    OnboardTerminalNode(const std::string& name, const BT::NodeConfig& config,
                        plane::flight_control::FlightControlApi* flight_control,
                        plane::state::StateStoreApi* state_store, const plane::core::AppConfig* app_config,
                        OnboardTerminalController* controller, const SuicideTaskContext* context = nullptr)
        : FlightActionNode(name, config, flight_control, state_store, app_config),
          controller_(controller),
          context_(context) {}

    static BT::PortsList providedPorts() { return {}; }

   protected:
    bool dispatch(std::string& error) override;
    BT::NodeStatus checkFinish() override;
    void onHalted() override;
    bool timeout_enabled() const override;
    void log_running_progress() const override;

   private:
    OnboardTerminalController* controller_ = nullptr;
    const SuicideTaskContext* context_ = nullptr;
};

}  // namespace plane::task

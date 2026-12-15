#pragma once

#include <string>

#include "task/nodes/flight_action_node.h"
#include "task/nodes/onboard_terminal_controller.h"

namespace plane::task {

/// 机载末制导行为树节点：在 midcourse_terminal 模式下承接中制导交班并运行 50 Hz 末端加速度闭环。
class OnboardTerminalNode final : public FlightActionNode {
   public:
    OnboardTerminalNode(const std::string& name, const BT::NodeConfig& config,
                        plane::flight_control::FlightControlApi* flight_control,
                        plane::state::StateStoreApi* state_store, const plane::core::AppConfig* app_config,
                        OnboardTerminalController* controller)
        : FlightActionNode(name, config, flight_control, state_store, app_config), controller_(controller) {}

    static BT::PortsList providedPorts() { return {}; }

   protected:
    bool dispatch(std::string& error) override;
    BT::NodeStatus checkFinish() override;
    void onHalted() override;
    bool timeout_enabled() const override;
    void log_running_progress() const override;

   private:
    OnboardTerminalController* controller_ = nullptr;
};

}  // namespace plane::task

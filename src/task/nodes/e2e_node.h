#pragma once

#include "task/nodes/e2e_controller.h"
#include "task/nodes/flight_action_node.h"
#include "task/suicide_task_context.h"

namespace plane::task {

/// 端到端反无制导节点：驱动 E2eController 60 Hz 闭环，直至超时、安全回退或外部中止。
class E2eNode final : public FlightActionNode {
   public:
    E2eNode(const std::string& name, const BT::NodeConfig& config,
            plane::flight_control::FlightControlApi* flight_control, plane::state::StateStoreApi* state_store,
            const plane::core::AppConfig* app_config, const SuicideTaskContext* context, E2eController* controller)
        : FlightActionNode(name, config, flight_control, state_store, app_config),
          context_(context),
          controller_(controller) {}

    static BT::PortsList providedPorts() { return {}; }

   protected:
    bool dispatch(std::string& error) override;
    BT::NodeStatus checkFinish() override;
    void onHalted() override;
    bool timeout_enabled() const override;

   private:
    const SuicideTaskContext* context_;
    E2eController* controller_;
};

}  // namespace plane::task

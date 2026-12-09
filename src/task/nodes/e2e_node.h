#pragma once

#include "task/nodes/e2e_controller.h"
#include "task/nodes/flight_action_node.h"
#include "task/suicide_task_context.h"

namespace plane::task {

/// 端到端制导节点：启动并监管独立 60 Hz E2eController 闭环线程。
class E2eGuidanceNode final : public FlightActionNode {
   public:
    E2eGuidanceNode(const std::string& name, const BT::NodeConfig& config,
                    plane::flight_control::FlightControlApi* flight_control, plane::state::StateStoreApi* state_store,
                    const plane::core::AppConfig* app_config, const SuicideTaskContext* context,
                    E2eController* controller)
        : FlightActionNode(name, config, flight_control, state_store, app_config),
          context_(context),
          controller_(controller) {}

    static BT::PortsList providedPorts() { return {}; }

   protected:
    bool dispatch(std::string& error) override;
    BT::NodeStatus checkFinish() override;
    void onHalted() override;
    bool timeout_enabled() const override;
    std::int64_t node_timeout_ms() const override;
    void onTimeout() override;

   private:
    const SuicideTaskContext* context_;
    E2eController* controller_;
};

}  // namespace plane::task

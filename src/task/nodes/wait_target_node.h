#pragma once

#include <cstdint>
#include <string>

#include "target/target_store_api.h"
#include "task/nodes/flight_action_node.h"
#include "task/suicide_task_context.h"

namespace plane::task {

/// 中制导首帧门控：只允许本次任务启动后收到有效目标时进入 Midcourse。
class WaitTargetNode final : public FlightActionNode {
   public:
    WaitTargetNode(const std::string& name, const BT::NodeConfig& config,
                   plane::flight_control::FlightControlApi* flight_control,
                   plane::state::StateStoreApi* state_store, const plane::core::AppConfig* app_config,
                   SuicideTaskContext* context, plane::target::TargetStoreApi* target_store)
        : FlightActionNode(name, config, flight_control, state_store, app_config),
          context_(context),
          target_store_(target_store) {}

    static BT::PortsList providedPorts() { return {}; }

   protected:
    bool dispatch(std::string& error) override;
    BT::NodeStatus checkFinish() override;
    bool timeout_enabled() const override;

   private:
    std::int64_t start_ms_ = 0;
    SuicideTaskContext* context_;
    plane::target::TargetStoreApi* target_store_;
};

}  // namespace plane::task

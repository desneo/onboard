#pragma once

#include <chrono>
#include <optional>

#include "task/nodes/flight_action_node.h"

namespace plane::task {

/// 末制导：维持 Start 期望状态，依据飞控状态保持运行或判定失败。
class TerminalGuidanceNode final : public FlightActionNode {
   public:
    TerminalGuidanceNode(const std::string& name, const BT::NodeConfig& config,
                         plane::flight_control::FlightControlApi* flight_control,
                         plane::state::StateStoreApi* state_store, const plane::core::AppConfig* app_config)
        : FlightActionNode(name, config, flight_control, state_store, app_config) {}

    static BT::PortsList providedPorts() { return {}; }

   protected:
    bool dispatch(std::string& error) override;
    BT::NodeStatus checkFinish() override;
    bool timeout_enabled() const override;
    void log_running_progress() const override;

   private:
    using Clock = std::chrono::steady_clock;
    Clock::time_point started_at_{};
    Clock::time_point last_start_sent_at_{};
    Clock::time_point last_status_received_at_{};
    bool striking_seen_ = false;
    std::uint64_t link_generation_ = 0;
    std::optional<plane::flight_control::TerminalGuidanceState> last_state_;
};

}  // namespace plane::task

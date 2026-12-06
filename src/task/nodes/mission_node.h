#pragma once

#include <cstdint>

#include "task/command_context.h"
#include "task/nodes/flight_action_node.h"

namespace plane::task {

/// 航点/航线指令节点：下发任务并依据实际飞控状态与任务进度判定运行异常与完成。
class MissionNode final : public FlightActionNode {
   public:
    MissionNode(const std::string& name, const BT::NodeConfig& config,
                plane::flight_control::FlightControlApi* flight_control, plane::state::StateStoreApi* state_store,
                const plane::core::AppConfig* app_config, const CommandContext* command_context)
        : FlightActionNode(name, config, flight_control, state_store, app_config), command_context_(command_context) {}

    static BT::PortsList providedPorts() { return {}; }

   protected:
    bool timeout_enabled() const override;
    bool dispatch(std::string& error) override;
    BT::NodeStatus checkFinish() override;
    void log_running_progress() const override;
    void onHalted() override;

   private:
    bool is_route() const;
    std::string action_label() const;

    const CommandContext* command_context_;
    bool mission_mode_seen_ = false;
    std::int64_t dispatch_start_ms_ = 0;
    std::int64_t mission_started_ms_ = 0;
    std::int64_t hold_exit_since_ms_ = 0;
    std::uint64_t dispatch_link_generation_ = 0;
    int expected_mission_total_ = 0;
};

}  // namespace plane::task

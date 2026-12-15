#pragma once

#include <behaviortree_cpp/control_node.h>

#include <cstddef>
#include <functional>
#include <string>

#include "core/config.h"
#include "flight_control/flight_control_api.h"
#include "task/suicide_task_context.h"

namespace plane::task {

/// 反无两阶段拦截控制节点：依次驱动 Midcourse 与末制导子节点；
/// 当首轮以 handover_ready（迎头）进入末制导后发生可重攻的业务打击失败，
/// 且配置启用 midcourse.reattack_following_on_failure 时，自动执行回合间清理并切回 Midcourse
/// 以 following（尾追）信号执行一次二次打击（最多重攻 1 次）。
class AntiUavInterceptNode final : public BT::ControlNode {
   public:
    using PrepareReattackCallback = std::function<bool(std::string& error)>;

    AntiUavInterceptNode(const std::string& name, const BT::NodeConfig& config,
                         plane::flight_control::FlightControlApi* flight_control,
                         const plane::core::AppConfig* app_config, SuicideTaskContext* context,
                         PrepareReattackCallback prepare_reattack_cb)
        : BT::ControlNode(name, config),
          flight_control_(flight_control),
          app_config_(app_config),
          context_(context),
          prepare_reattack_cb_(std::move(prepare_reattack_cb)) {}

    static BT::PortsList providedPorts() { return {}; }

    void halt() override;

   private:
    BT::NodeStatus tick() override;
    bool can_reattack_to_following(bool terminal_retryable) const;

    plane::flight_control::FlightControlApi* flight_control_ = nullptr;
    const plane::core::AppConfig* app_config_ = nullptr;
    SuicideTaskContext* context_ = nullptr;
    PrepareReattackCallback prepare_reattack_cb_;
    std::size_t current_child_idx_ = 0;
};

}  // namespace plane::task

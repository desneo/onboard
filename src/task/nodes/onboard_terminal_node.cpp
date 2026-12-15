#include "task/nodes/onboard_terminal_node.h"

#include <magic_enum/magic_enum.hpp>
#include <spdlog/spdlog.h>

namespace plane::task {

bool OnboardTerminalNode::dispatch(std::string& error) {
    const bool reattack_armed =
        context_ != nullptr &&
        app_config_->anti_uav_guidance_mode == plane::core::AntiUavGuidanceMode::MidcourseOnboardTerminal &&
        app_config_->midcourse_reattack_following_on_failure && app_config_->midcourse_enter_on_handover &&
        context_->attackAttempt == 1 &&
        context_->activeHandoverSignal == plane::core::MidcourseHandoverSignal::HandoverReady;
    bool retryable = false;
    if (controller_->activate(error, reattack_armed, &retryable)) {
        return true;
    }
    record_failure(error, retryable);
    return false;
}

BT::NodeStatus OnboardTerminalNode::checkFinish() {
    std::string error;
    bool retryable = false;
    if (controller_->poll(error, &retryable) == OnboardTerminalController::Status::Failure) {
        SPDLOG_ERROR("机载末制导失败: retryable={} 原因={}", retryable, error);
        record_failure(error, retryable);
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
}

void OnboardTerminalNode::onHalted() {
    FlightActionNode::onHalted();
    controller_->stop();
}

bool OnboardTerminalNode::timeout_enabled() const { return false; }

void OnboardTerminalNode::log_running_progress() const {
    const auto status = controller_->latest_status();
    SPDLOG_INFO("机载末制导运行中: state={} ready={}", magic_enum::enum_name(status.state), status.ready);
}

}  // namespace plane::task

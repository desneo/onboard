#include "task/nodes/onboard_terminal_node.h"

#include <magic_enum/magic_enum.hpp>
#include <spdlog/spdlog.h>

namespace plane::task {

bool OnboardTerminalNode::dispatch(std::string& error) {
    if (controller_->activate(error)) {
        return true;
    }
    record_failure(error);
    return false;
}

BT::NodeStatus OnboardTerminalNode::checkFinish() {
    std::string error;
    if (controller_->poll(error) == OnboardTerminalController::Status::Failure) {
        SPDLOG_ERROR("机载末制导失败: {}", error);
        record_failure(error);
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

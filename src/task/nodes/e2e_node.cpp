#include "task/nodes/e2e_node.h"

#include <spdlog/spdlog.h>

namespace plane::task {

bool E2eGuidanceNode::dispatch(std::string& error) {
    if (controller_->begin(context_->targetTrackId, error)) {
        return true;
    }
    record_failure(error);
    return false;
}

BT::NodeStatus E2eGuidanceNode::checkFinish() {
    std::string error;
    const auto status = controller_->tick(error);
    if (status == E2eController::TickResult::Completed) {
        return BT::NodeStatus::SUCCESS;
    }
    if (status == E2eController::TickResult::Failure) {
        SPDLOG_ERROR("E2E 制导失败: {}", error);
        record_failure(error);
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
}

void E2eGuidanceNode::onHalted() {
    FlightActionNode::onHalted();
    controller_->stop();
    flight_control_->clear_offboard();
}

bool E2eGuidanceNode::timeout_enabled() const { return app_config_->e2e_timeout_ms > 0; }

std::int64_t E2eGuidanceNode::node_timeout_ms() const { return app_config_->e2e_timeout_ms; }

void E2eGuidanceNode::onTimeout() {
    controller_->stop();
    flight_control_->clear_offboard();
    std::string hold_err;
    if (!flight_control_->hold(hold_err) && !hold_err.empty()) {
        SPDLOG_WARN("E2E 节点超时后切回 Hold 失败: {}", hold_err);
    }
}

}  // namespace plane::task

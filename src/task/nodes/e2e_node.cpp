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

bool E2eGuidanceNode::timeout_enabled() const { return false; }

}  // namespace plane::task

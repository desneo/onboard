#include "task/nodes/e2e_node.h"

#include <spdlog/spdlog.h>

namespace plane::task {

bool E2eNode::dispatch(std::string& error) {
    if (controller_->activate_or_begin(context_->targetTrackId, context_->targetHistoryStartRevision, error)) {
        return true;
    }
    record_failure(error);
    return false;
}

BT::NodeStatus E2eNode::checkFinish() {
    std::string error;
    if (controller_->poll(error) == E2eController::Status::Failure) {
        SPDLOG_ERROR("E2E 制导失败: {}", error);
        record_failure(error);
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
}

void E2eNode::onHalted() {
    FlightActionNode::onHalted();
    controller_->stop();
}

bool E2eNode::timeout_enabled() const { return false; }

}  // namespace plane::task

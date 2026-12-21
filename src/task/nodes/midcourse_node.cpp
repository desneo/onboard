#include "task/nodes/midcourse_node.h"

#include <spdlog/spdlog.h>

namespace plane::task {

bool MidcourseNode::dispatch(std::string& error) {
    if (controller_->begin(context_->targetTrackId, context_->targetHistoryStartRevision, error,
                           context_->activeHandoverSignal, context_->attackAttempt, context_->taskId)) {
        return true;
    }
    record_failure(error);
    return false;
}

BT::NodeStatus MidcourseNode::checkFinish() {
    std::string error;
    const auto result = controller_->tick(error);
    if (result == MidcourseController::TickResult::Failure) {
        SPDLOG_ERROR("中段制导失败: {}", error);
        record_failure(error);
        return BT::NodeStatus::FAILURE;
    }
    if (result == MidcourseController::TickResult::Handover) {
        controller_->stop();
        return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
}

void MidcourseNode::onHalted() {
    FlightActionNode::onHalted();
    controller_->stop();
}

bool MidcourseNode::timeout_enabled() const { return false; }

}  // namespace plane::task

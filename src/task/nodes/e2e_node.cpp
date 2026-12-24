#include "task/nodes/e2e_node.h"

#include <spdlog/spdlog.h>

namespace plane::task {

bool E2eNode::dispatch(std::string& error) {
    const bool reattack_armed =
        app_config_->anti_uav_guidance_mode == plane::core::AntiUavGuidanceMode::MidcourseE2e &&
        app_config_->midcourse_reattack_following_on_failure && app_config_->midcourse_enter_on_handover &&
        context_->attackAttempt == 1 &&
        context_->activeHandoverSignal == plane::core::MidcourseHandoverSignal::HandoverReady;
    bool retryable = false;
    if (controller_->activate_or_begin(context_->targetTrackId, context_->targetHistoryStartRevision, error,
                                       reattack_armed, &retryable)) {
        return true;
    }
    record_failure(error, retryable);
    return false;
}

BT::NodeStatus E2eNode::checkFinish() {
    std::string error;
    bool retryable = false;
    if (controller_->poll(error, &retryable) == E2eController::Status::Failure) {
        SPDLOG_ERROR("E2E 制导失败: retryable={} 原因={}", retryable, error);
        record_failure(error, retryable);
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

#include "task/nodes/anti_uav_intercept_node.h"

#include <spdlog/spdlog.h>

#include <string>

#include "task/nodes/flight_action_node.h"

namespace plane::task {

void AntiUavInterceptNode::halt() {
    current_child_idx_ = 0;
    BT::ControlNode::halt();
}

bool AntiUavInterceptNode::can_reattack_to_following(bool terminal_retryable) const {
    if (!terminal_retryable || app_config_ == nullptr || context_ == nullptr || flight_control_ == nullptr) {
        return false;
    }
    if (!app_config_->midcourse_reattack_following_on_failure || !app_config_->midcourse_enter_on_handover) {
        return false;
    }
    if (context_->attackAttempt != 1 ||
        context_->activeHandoverSignal != plane::core::MidcourseHandoverSignal::HandoverReady) {
        return false;
    }
    if (app_config_->anti_uav_guidance_mode == plane::core::AntiUavGuidanceMode::MidcoursePx4Terminal &&
        app_config_->fc_rc_smooth_takeover_enabled &&
        flight_control_->rc_smooth_takeover_switch_state() == plane::flight_control::RcSwitchState::Inactive) {
        return false;
    }
    return flight_control_->control_can_advance();
}

BT::NodeStatus AntiUavInterceptNode::tick() {
    if (children_nodes_.size() != 2) {
        const std::string detail = "AntiUavIntercept 节点必须包含恰好 2 个子节点（中制导与末制导）";
        SPDLOG_ERROR("{}", detail);
        if (config().blackboard) {
            config().blackboard->set(FlightActionNode::kFailureDetail, detail);
            config().blackboard->set(FlightActionNode::kFailureRetryable, false);
        }
        return BT::NodeStatus::FAILURE;
    }

    setStatus(BT::NodeStatus::RUNNING);

    while (current_child_idx_ < children_nodes_.size()) {
        BT::TreeNode* child = children_nodes_[current_child_idx_];
        const BT::NodeStatus child_status = child->executeTick();
        if (child_status == BT::NodeStatus::RUNNING) {
            return BT::NodeStatus::RUNNING;
        }
        if (child_status == BT::NodeStatus::SUCCESS) {
            ++current_child_idx_;
            continue;
        }
        if (child_status == BT::NodeStatus::FAILURE) {
            // 中制导阶段失败（current_child_idx_ == 0）直接结束，不触发二次尾追。
            if (current_child_idx_ == 0) {
                resetChildren();
                current_child_idx_ = 0;
                return BT::NodeStatus::FAILURE;
            }

            bool terminal_retryable = false;
            std::string failure_detail;
            if (config().blackboard) {
                static_cast<void>(config().blackboard->get(FlightActionNode::kFailureRetryable, terminal_retryable));
                static_cast<void>(config().blackboard->get(FlightActionNode::kFailureDetail, failure_detail));
            }
            if (!can_reattack_to_following(terminal_retryable)) {
                resetChildren();
                current_child_idx_ = 0;
                return BT::NodeStatus::FAILURE;
            }

            std::string prepare_error;
            if (!prepare_reattack_cb_ || !prepare_reattack_cb_(prepare_error)) {
                const std::string combined =
                    failure_detail.empty()
                        ? ("迎头打击失败且转入二次尾追准备失败: " + prepare_error)
                        : (failure_detail + "；转入二次尾追准备失败: " + prepare_error);
                SPDLOG_ERROR("{}", combined);
                if (config().blackboard) {
                    config().blackboard->set(FlightActionNode::kFailureDetail, combined);
                    config().blackboard->set(FlightActionNode::kFailureRetryable, false);
                }
                resetChildren();
                current_child_idx_ = 0;
                return BT::NodeStatus::FAILURE;
            }

            context_->activeHandoverSignal = plane::core::MidcourseHandoverSignal::Following;
            context_->attackAttempt = 2;
            SPDLOG_WARN(
                "首轮迎头打击失败（{}），已完成回合间清理，自动切回中制导并以 following 信号执行二次尾追打击: "
                "trackId={} attack_attempt={}",
                failure_detail.empty() ? "末制导打击失败" : failure_detail,
                context_->targetTrackId.empty() ? "<自动>" : context_->targetTrackId, context_->attackAttempt);
            if (config().blackboard) {
                config().blackboard->set(FlightActionNode::kFailureDetail, std::string{});
                config().blackboard->set(FlightActionNode::kFailureRetryable, false);
            }
            resetChildren();
            current_child_idx_ = 0;
            return BT::NodeStatus::RUNNING;
        }
        resetChildren();
        current_child_idx_ = 0;
        return BT::NodeStatus::FAILURE;
    }

    resetChildren();
    current_child_idx_ = 0;
    return BT::NodeStatus::SUCCESS;
}

}  // namespace plane::task

#include "task/nodes/terminal_guidance_node.h"

#include <magic_enum/magic_enum.hpp>
#include <spdlog/spdlog.h>

namespace plane::task {

namespace {
constexpr auto kCommandRetryInterval = std::chrono::milliseconds(50);
}

bool TerminalGuidanceNode::dispatch(std::string& error) {
    started_at_ = Clock::now();
    last_start_sent_at_ = started_at_;
    last_status_received_at_ = started_at_;
    striking_seen_ = false;
    last_state_.reset();
    const auto status = flight_control_->terminal_guidance_status();
    if (!status) {
        error = "飞控末制导状态不可用";
        return false;
    }
    link_generation_ = status->link_generation;
    if (!flight_control_->start_terminal_guidance(link_generation_, error)) {
        return false;
    }
    SPDLOG_INFO("末制导节点已启动，开始等待 state=Striking");
    return true;
}

BT::NodeStatus TerminalGuidanceNode::checkFinish() {
    const auto flight_status = flight_control_->flight_status();
    if (!flight_status.connected || flight_status.link_generation != link_generation_) {
        record_failure("末制导运行期间飞控连接断开或代次变化（connected=" +
                       std::string(flight_status.connected ? "true" : "false") +
                       " link_generation=" + std::to_string(flight_status.link_generation) + "）");
        return BT::NodeStatus::FAILURE;
    }
    const auto now = Clock::now();
    const auto status = flight_control_->terminal_guidance_status();
    if (status && status->link_generation == link_generation_ && status->received_at != Clock::time_point{} &&
        status->received_at <= now &&
        now - status->received_at <=
            std::chrono::milliseconds(app_config_->px4_terminal_status_timeout_ms)) {
        last_status_received_at_ = status->received_at;
        last_state_ = status->state;
        switch (status->state) {
            case plane::flight_control::TerminalGuidanceState::NotStarted:
                if (striking_seen_) {
                    record_failure("末制导运行期间 state 异常恢复为 NotStarted", /*retryable=*/true);
                    return BT::NodeStatus::FAILURE;
                }
                break;
            case plane::flight_control::TerminalGuidanceState::Striking:
                if (!striking_seen_) {
                    striking_seen_ = true;
                    SPDLOG_INFO("末制导已进入打击状态: state=Striking");
                }
                return BT::NodeStatus::RUNNING;
            case plane::flight_control::TerminalGuidanceState::Failed:
                record_failure("飞控上报末制导打击失败: state=Failed", /*retryable=*/true);
                return BT::NodeStatus::FAILURE;
        }
    }

    if (striking_seen_) {
        if (now - last_status_received_at_ >
            std::chrono::milliseconds(app_config_->px4_terminal_status_timeout_ms)) {
            record_failure("末制导状态更新超时（status_timeout_ms=" +
                           std::to_string(app_config_->px4_terminal_status_timeout_ms) + "）");
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }

    if (now - started_at_ >= std::chrono::milliseconds(app_config_->px4_terminal_start_timeout_ms)) {
        record_failure("末制导启动确认超时（start_timeout_ms=" +
                           std::to_string(app_config_->px4_terminal_start_timeout_ms) + "）",
                       /*retryable=*/true);
        return BT::NodeStatus::FAILURE;
    }
    if (now - last_start_sent_at_ >= kCommandRetryInterval) {
        std::string error;
        if (!flight_control_->start_terminal_guidance(link_generation_, error)) {
            record_failure("末制导 Start 重试失败: " + error);
            return BT::NodeStatus::FAILURE;
        }
        last_start_sent_at_ = now;
    }
    return BT::NodeStatus::RUNNING;
}

bool TerminalGuidanceNode::timeout_enabled() const { return false; }

void TerminalGuidanceNode::log_running_progress() const {
    SPDLOG_INFO("末制导运行中: state={}",
                last_state_ ? std::string(magic_enum::enum_name(*last_state_)) : "<无状态>");
}

}  // namespace plane::task

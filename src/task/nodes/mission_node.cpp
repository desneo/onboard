#include "task/nodes/mission_node.h"

#include "task/nodes/mission_status_utils.h"

namespace plane::task {

bool MissionNode::is_route() const {
    return command_context_ != nullptr && command_context_->type == plane::common::CommandType::Route;
}

std::string MissionNode::action_label() const { return is_route() ? "航线" : "单航点"; }

bool MissionNode::timeout_enabled() const { return !is_route(); }

bool MissionNode::dispatch(std::string& error) {
    mission_mode_seen_ = false;
    dispatch_start_ms_ = 0;
    mission_started_ms_ = 0;
    hold_exit_since_ms_ = 0;
    dispatch_link_generation_ = 0;
    expected_mission_total_ = 0;

    if (command_context_ == nullptr || command_context_->waypoints.empty()) {
        error = "航点为空";
        return false;
    }

    const plane::flight_control::FlightStatus status = flight_control_->flight_status();
    if (const std::string preflight_error = mission_preflight_error(status, action_label());
        !preflight_error.empty()) {
        error = preflight_error;
        return false;
    }

    dispatch_start_ms_ = plane::core::now_ms();
    dispatch_link_generation_ = status.link_generation;
    expected_mission_total_ = is_route() ? static_cast<int>(command_context_->waypoints.size()) : 1;

    const bool ok = is_route() ? flight_control_->execute_route(command_context_->waypoints, error)
                               : flight_control_->goto_waypoint(command_context_->waypoints.front(), error);
    if (!ok) {
        return false;
    }
    mission_started_ms_ = plane::core::now_ms();
    return true;
}

BT::NodeStatus MissionNode::checkFinish() {
    const plane::flight_control::FlightStatus status = flight_control_->flight_status();
    const std::int64_t now = plane::core::now_ms();
    const std::string label = action_label();

    auto fail = [&](std::string detail, bool include_status_text = true) {
        if (include_status_text) {
            append_recent_status_text(detail, status, dispatch_start_ms_);
        }
        record_failure(detail);
        SPDLOG_ERROR("{}", detail);
        return BT::NodeStatus::FAILURE;
    };

    if (!status.connected || status.link_generation != dispatch_link_generation_) {
        return fail(label + "执行期间飞控连接断开或已重连（connected=" + bool_text(status.connected) +
                        " link_generation=" + std::to_string(status.link_generation) + "）",
                    false);
    }

    // 优先判定任务完成，避免末航点到达与飞控切回 Hold 之间的遥测顺序竞态。
    if (expected_mission_total_ > 0 && status.mission_total == expected_mission_total_ &&
        status.mission_current >= status.mission_total) {
        return BT::NodeStatus::SUCCESS;
    }

    if (!status.armed) {
        return fail(label + "执行期间飞机已上锁（armed=false flight_mode=" + flight_mode_text(status.flight_mode) +
                    "）");
    }

    if (!status.in_air || status.on_ground) {
        return fail(label + "执行期间飞机离地状态丢失（in_air=" + bool_text(status.in_air) +
                    " on_ground=" + bool_text(status.on_ground) + " flight_mode=" +
                    flight_mode_text(status.flight_mode) + "）");
    }

    if (mission_mode_seen_ && status.mission_progress_received && status.mission_total != expected_mission_total_) {
        return fail(label + "航点总数异常变化（expected=" + std::to_string(expected_mission_total_) +
                    " mission_total=" + std::to_string(status.mission_total) +
                    " flight_mode=" + flight_mode_text(status.flight_mode) + "）");
    }

    if (status.flight_mode == "Mission") {
        mission_mode_seen_ = true;
        hold_exit_since_ms_ = 0;
        return BT::NodeStatus::RUNNING;
    }

    if (!mission_mode_seen_) {
        const std::int64_t timeout_ms = app_config_->bt_mission_start_timeout_ms;
        if (now - mission_started_ms_ > timeout_ms) {
            return fail(label + "启动异常：StartMission 后超过 " + std::to_string(timeout_ms) +
                        " 毫秒仍未进入 Mission 模式（flight_mode=" + flight_mode_text(status.flight_mode) +
                        " armed=" + bool_text(status.armed) + " in_air=" + bool_text(status.in_air) + "）");
        }
        return BT::NodeStatus::RUNNING;
    }

    if (status.flight_mode == "Hold") {
        if (hold_exit_since_ms_ == 0) {
            hold_exit_since_ms_ = now;
        }
        if (now - hold_exit_since_ms_ > kMissionHoldExitGraceMs) {
            return fail(label + "执行期间飞控退出 Mission 模式（flight_mode=Hold mission_current=" +
                        std::to_string(status.mission_current) +
                        " mission_total=" + std::to_string(status.mission_total) + "）");
        }
        return BT::NodeStatus::RUNNING;
    }

    return fail(label + "执行期间飞控异常退出 Mission 模式（flight_mode=" + flight_mode_text(status.flight_mode) +
                " mission_current=" + std::to_string(status.mission_current) +
                " mission_total=" + std::to_string(status.mission_total) + "）");
}

void MissionNode::log_running_progress() const {
    const auto status = flight_control_->flight_status();
    if (!mission_mode_seen_) {
        SPDLOG_INFO("节点 {} 等待进入 Mission 模式，flight_mode={}", name(), flight_mode_text(status.flight_mode));
        return;
    }
    if (!status.mission_progress_received || status.mission_total <= 0 || status.mission_current < 0) {
        SPDLOG_INFO("节点 {} 等待航点进度遥测", name());
        return;
    }
    if (status.mission_current < status.mission_total) {
        SPDLOG_INFO("{}飞行中，航点进度 {}/{}", action_label(), status.mission_current + 1, status.mission_total);
    }
}

void MissionNode::onHalted() {
    mission_mode_seen_ = false;
    hold_exit_since_ms_ = 0;
    FlightActionNode::onHalted();
}

}  // namespace plane::task

#include "task/nodes/adjust_height_node.h"

#include <spdlog/spdlog.h>

#include <cmath>
#include <string>

#include "task/nodes/mission_status_utils.h"

namespace plane::task {

bool AdjustHeightNode::dispatch(std::string& error) {
    already_at_target_ = false;
    temporary_mission_active_ = false;
    mission_mode_seen_ = false;
    dispatch_start_ms_ = 0;
    mission_started_ms_ = 0;
    hold_exit_since_ms_ = 0;
    dispatch_link_generation_ = 0;

    if (command_context_ == nullptr || command_context_->waypoints.empty()) {
        error = "航线首航点为空";
        return false;
    }
    target_relative_height_m_ = command_context_->waypoints.front().height;
    if (!std::isfinite(target_relative_height_m_) || target_relative_height_m_ <= 0.0F) {
        error = "首航点相对高度必须为有限正数";
        return false;
    }

    const plane::flight_control::FlightStatus status = flight_control_->flight_status();
    if (const std::string preflight_error = mission_preflight_error(status, "调整高度"); !preflight_error.empty()) {
        error = preflight_error;
        return false;
    }

    const auto state = state_store_->own_state();
    if (!std::isfinite(state.geoPos.latitude) || !std::isfinite(state.geoPos.longitude) ||
        !std::isfinite(state.geoPos.height)) {
        error = "本机位置遥测不可用";
        return false;
    }
    const float error_m = target_relative_height_m_ - state.geoPos.height;
    const float tolerance_m = static_cast<float>(app_config_->bt_height_adjust_tolerance_m);
    if (std::fabs(error_m) <= tolerance_m) {
        already_at_target_ = true;
        SPDLOG_INFO("相对高度已在容差内: geoPos.height={:.1f} target_relative_height_m_={:.1f}", state.geoPos.height,
                    target_relative_height_m_);
        return true;
    }

    plane::common::GeoPoint temporary_waypoint = state.geoPos;
    temporary_waypoint.height = target_relative_height_m_;
    SPDLOG_INFO(
        "通过临时航点调整相对高度: latitude={:.6f} longitude={:.6f} geoPos.height={:.1f} "
        "target_relative_height_m_={:.1f} error_m={:.1f}",
        temporary_waypoint.latitude, temporary_waypoint.longitude, state.geoPos.height, target_relative_height_m_,
        error_m);

    dispatch_start_ms_ = plane::core::now_ms();
    dispatch_link_generation_ = status.link_generation;
    if (!flight_control_->goto_waypoint(temporary_waypoint, error)) {
        return false;
    }
    mission_started_ms_ = plane::core::now_ms();
    temporary_mission_active_ = true;
    return true;
}

BT::NodeStatus AdjustHeightNode::checkFinish() {
    if (already_at_target_) {
        return BT::NodeStatus::SUCCESS;
    }

    const plane::flight_control::FlightStatus status = flight_control_->flight_status();
    const auto state = state_store_->own_state();
    const std::int64_t now = plane::core::now_ms();
    const std::string flight_mode = !status.flight_mode.empty() ? status.flight_mode : state.flightMode;

    auto fail = [&](std::string detail, bool stop_mission, bool include_status_text = true) {
        if (include_status_text) {
            append_recent_status_text(detail, status, dispatch_start_ms_);
        }
        record_failure(detail);
        SPDLOG_ERROR("{}", detail);
        if (stop_mission) {
            stop_temporary_mission();
        } else {
            temporary_mission_active_ = false;
        }
        return BT::NodeStatus::FAILURE;
    };

    if (!status.connected || status.link_generation != dispatch_link_generation_) {
        return fail("调整高度期间飞控连接断开或已重连（connected=" + std::string(bool_text(status.connected)) +
                        " link_generation=" + std::to_string(status.link_generation) + "）",
                    false, false);
    }

    if (!status.armed) {
        return fail("调整高度期间飞机已上锁（armed=false flight_mode=" + flight_mode_text(flight_mode) + "）", false);
    }

    if (!status.in_air || status.on_ground) {
        return fail("调整高度期间飞机离地状态丢失", true);
    }

    if (flight_mode == "Mission") {
        mission_mode_seen_ = true;
        hold_exit_since_ms_ = 0;
    }

    const float error_m = target_relative_height_m_ - state.geoPos.height;
    const float tolerance_m = static_cast<float>(app_config_->bt_height_adjust_tolerance_m);
    const bool mission_finished = status.mission_total > 0 && status.mission_current >= status.mission_total;
    const bool height_reached = std::fabs(error_m) <= tolerance_m;

    if (mission_finished && height_reached && flight_mode != "Mission") {
        temporary_mission_active_ = false;
        SPDLOG_INFO("临时航点高度调整完成: geoPos.height={:.1f} target_relative_height_m_={:.1f} flightMode={}",
                    state.geoPos.height, target_relative_height_m_, flight_mode);
        return BT::NodeStatus::SUCCESS;
    }

    if (!mission_mode_seen_) {
        const std::int64_t timeout_ms = app_config_->bt_mission_start_timeout_ms;
        if (now - mission_started_ms_ > timeout_ms) {
            return fail("调整高度启动异常：StartMission 后超过 " + std::to_string(timeout_ms) +
                            " 毫秒仍未进入 Mission 模式（flight_mode=" + flight_mode_text(flight_mode) + "）",
                        false);
        }
        return BT::NodeStatus::RUNNING;
    }

    if (flight_mode == "Mission") {
        return BT::NodeStatus::RUNNING;
    }

    if (flight_mode == "Hold") {
        if (hold_exit_since_ms_ == 0) {
            hold_exit_since_ms_ = now;
        }
        if (!mission_finished) {
            if (now - hold_exit_since_ms_ > kMissionHoldExitGraceMs) {
                return fail("调整高度期间飞控退出 Mission 模式（flight_mode=Hold mission_current=" +
                                std::to_string(status.mission_current) +
                                " mission_total=" + std::to_string(status.mission_total) + "）",
                            false);
            }
            return BT::NodeStatus::RUNNING;
        }
        if (now - hold_exit_since_ms_ > kAdjustHeightSettleGraceMs) {
            return fail(
                fmt::format("调整高度临时航点已结束但相对高度未达目标（geoPos.height={:.1f} "
                            "target_relative_height_m_={:.1f}）",
                            state.geoPos.height, target_relative_height_m_),
                false);
        }
        return BT::NodeStatus::RUNNING;
    }

    return fail("调整高度期间飞控异常退出 Mission 模式（flight_mode=" + flight_mode_text(flight_mode) +
                    " mission_current=" + std::to_string(status.mission_current) +
                    " mission_total=" + std::to_string(status.mission_total) + "）",
                false);
}

void AdjustHeightNode::log_running_progress() const {
    const auto state = state_store_->own_state();
    if (has_loggable_altitude(state)) {
        SPDLOG_INFO("节点 {} 运行中，geoPos.height={:.1f} target_relative_height_m_={:.1f}", name(),
                    state.geoPos.height, target_relative_height_m_);
    } else {
        SPDLOG_INFO("节点 {} 运行中，位置遥测不可用，target_relative_height_m_={:.1f}", name(),
                    target_relative_height_m_);
    }
}

void AdjustHeightNode::onTimeout() { stop_temporary_mission(); }

void AdjustHeightNode::onHalted() {
    mission_mode_seen_ = false;
    hold_exit_since_ms_ = 0;
    temporary_mission_active_ = false;
    FlightActionNode::onHalted();
}

void AdjustHeightNode::stop_temporary_mission() {
    if (!temporary_mission_active_) {
        return;
    }
    temporary_mission_active_ = false;
    std::string error;
    if (flight_control_->control_can_advance() && !flight_control_->hold(error)) {
        SPDLOG_ERROR("停止临时高度航点失败: {}", error);
    }
}

}  // namespace plane::task

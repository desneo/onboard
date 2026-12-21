#pragma once

#include <cstdint>
#include <string>

#include "flight_control/flight_control_api.h"

namespace plane::task {

/// 进入 Mission 后若切入 Hold，需避让 ManualTakeover 的 1200 ms 航点完成核对窗口。
inline constexpr std::int64_t kMissionHoldExitGraceMs = 1500;

/// 临时高度航点完成后等待相对高度遥测稳定的最大时间（毫秒）。
inline constexpr std::int64_t kAdjustHeightSettleGraceMs = 2000;

inline const char* bool_text(bool value) { return value ? "true" : "false"; }

inline std::string flight_mode_text(const std::string& mode) { return mode.empty() ? "Unknown" : mode; }

/// 附加本次任务下发之后收到的飞控告警级 STATUSTEXT 原文，保留原始 type 和 text。
inline void append_recent_status_text(std::string& detail, const plane::flight_control::FlightStatus& status,
                                      std::int64_t since_ms) {
    if (status.last_alert_status_text.empty() || status.last_alert_status_text_ms < since_ms) {
        return;
    }
    const std::string type =
        status.last_alert_status_text_type.empty() ? "Unknown" : status.last_alert_status_text_type;
    detail += "，最近飞控提示：type=" + type + " text=" + status.last_alert_status_text;
}

/// 航点/航线/临时高度航点下发前的统一飞控状态校验。
inline std::string mission_preflight_error(const plane::flight_control::FlightStatus& status,
                                           const std::string& action_label) {
    if (!status.connected) {
        return "飞控未连接，无法执行" + action_label;
    }
    if (!status.armed) {
        return "飞机未解锁，无法执行" + action_label + "（armed=false flight_mode=" +
               flight_mode_text(status.flight_mode) + "）";
    }
    if (!status.in_air || status.on_ground) {
        return "飞机未起飞，无法执行" + action_label + "（in_air=" + bool_text(status.in_air) +
               " on_ground=" + bool_text(status.on_ground) + " flight_mode=" + flight_mode_text(status.flight_mode) +
               "）";
    }
    return {};
}

}  // namespace plane::task

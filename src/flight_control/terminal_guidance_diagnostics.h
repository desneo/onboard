#pragma once

#include <fmt/format.h>

#include <cstdint>
#include <optional>
#include <string>

#include "core/log_value.h"

namespace plane::flight_control {

inline constexpr std::uint8_t kTerminalGuidanceReadyMask = 0x0F;

inline std::string terminal_guidance_ready_msg_text(std::uint8_t ready_msg,
                                                    const std::optional<float>& relative_altitude_m) {
    const auto altitude_text =
        relative_altitude_m
            ? fmt::format("{:.1f} m", plane::core::normalize_log_zero(*relative_altitude_m, 1))
            : std::string("不可用");
    return fmt::format("目标{}，飞机{}，高度条件{}（geoPos.height={}），遥控器打击开关{}",
                       (ready_msg & 0x01U) != 0 ? "已识别" : "未识别",
                       (ready_msg & 0x02U) != 0 ? "已解锁" : "未解锁",
                       (ready_msg & 0x04U) != 0 ? "已满足" : "未满足", altitude_text,
                       (ready_msg & 0x08U) != 0 ? "已就绪" : "未就绪");
}

}  // namespace plane::flight_control

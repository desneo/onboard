#pragma once

#include <mavsdk/plugins/telemetry/telemetry.h>

#include <cstdint>

namespace plane::flight_control {

/// 解码 PX4 `px4_custom_mode`（与 HEARTBEAT / CURRENT_MODE 中 `custom_mode` 字段一致）。
inline mavsdk::Telemetry::FlightMode decode_px4_custom_mode(std::uint32_t custom_mode) {
    using FlightMode = mavsdk::Telemetry::FlightMode;
    const auto main_mode = static_cast<std::uint8_t>((custom_mode >> 16U) & 0xFFU);
    const auto sub_mode = static_cast<std::uint8_t>((custom_mode >> 24U) & 0xFFU);

    switch (main_mode) {
        case 1U:  // PX4_CUSTOM_MAIN_MODE_MANUAL
            return FlightMode::Manual;
        case 2U:  // PX4_CUSTOM_MAIN_MODE_ALTCTL
            return FlightMode::Altctl;
        case 3U:  // PX4_CUSTOM_MAIN_MODE_POSCTL
            return FlightMode::Posctl;
        case 4U:  // PX4_CUSTOM_MAIN_MODE_AUTO
            switch (sub_mode) {
                case 1U:  // PX4_CUSTOM_SUB_MODE_AUTO_READY
                    return FlightMode::Ready;
                case 2U:  // PX4_CUSTOM_SUB_MODE_AUTO_TAKEOFF
                case 10U:  // PX4_CUSTOM_SUB_MODE_AUTO_VTOL_TAKEOFF
                    return FlightMode::Takeoff;
                case 3U:  // PX4_CUSTOM_SUB_MODE_AUTO_LOITER
                    return FlightMode::Hold;
                case 4U:  // PX4_CUSTOM_SUB_MODE_AUTO_MISSION
                    return FlightMode::Mission;
                case 5U:  // PX4_CUSTOM_SUB_MODE_AUTO_RTL
                    return FlightMode::ReturnToLaunch;
                case 6U:  // PX4_CUSTOM_SUB_MODE_AUTO_LAND
                case 9U:  // PX4_CUSTOM_SUB_MODE_AUTO_PRECLAND
                    return FlightMode::Land;
                case 8U:  // PX4_CUSTOM_SUB_MODE_AUTO_FOLLOW_TARGET
                    return FlightMode::FollowMe;
                default:
                    return FlightMode::Unknown;
            }
        case 5U:  // PX4_CUSTOM_MAIN_MODE_ACRO
            return FlightMode::Acro;
        case 6U:  // PX4_CUSTOM_MAIN_MODE_OFFBOARD
            return FlightMode::Offboard;
        case 7U:  // PX4_CUSTOM_MAIN_MODE_STABILIZED
            return FlightMode::Stabilized;
        case 8U:  // PX4_CUSTOM_MAIN_MODE_RATTITUDE
            return FlightMode::Rattitude;
        default:
            return FlightMode::Unknown;
    }
}

}  // namespace plane::flight_control

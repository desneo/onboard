#pragma once

#if __has_include(<mavsdk/mavlink_address.hpp>)
#include <mavsdk/mavlink_address.hpp>
#include <mavsdk/mavlink_include.hpp>
#else
#include <mavsdk/mavlink_address.h>
#include <mavsdk/mavlink_include.h>
#endif

#include <array>
#include <cstdint>
#include <optional>

#include "flight_control/flight_control_api.h"

namespace plane::flight_control::terminal_protocol {

inline constexpr std::uint16_t kStatusPayloadType = 32768;
inline constexpr std::uint16_t kCommandPayloadType = 32769;
inline constexpr std::uint8_t kStop = 0;
inline constexpr std::uint8_t kStart = 1;

struct DecodedStatus {
    bool ready = false;
    std::uint8_t ready_msg = 0;
    TerminalGuidanceState state = TerminalGuidanceState::NotStarted;
};

inline std::optional<DecodedStatus> decode_status(const mavlink_message_t& message, std::uint8_t source_system,
                                                  std::uint8_t source_component, std::uint8_t own_system,
                                                  std::uint8_t own_component) {
    if (message.msgid != MAVLINK_MSG_ID_TUNNEL || message.sysid != source_system ||
        message.compid != source_component) {
        return std::nullopt;
    }
    mavlink_tunnel_t tunnel{};
    mavlink_msg_tunnel_decode(&message, &tunnel);
    const bool broadcast_target = tunnel.target_system == 0 && tunnel.target_component == 0;
    const bool directed_target = tunnel.target_system == own_system &&
                                 (tunnel.target_component == 0 || tunnel.target_component == own_component);
    if ((!broadcast_target && !directed_target) || tunnel.payload_type != kStatusPayloadType ||
        tunnel.payload_length != 3 || tunnel.payload[0] > 1 ||
        tunnel.payload[2] > static_cast<std::uint8_t>(TerminalGuidanceState::Failed)) {
        return std::nullopt;
    }
    return DecodedStatus{tunnel.payload[0] != 0, tunnel.payload[1],
                         static_cast<TerminalGuidanceState>(tunnel.payload[2])};
}

inline mavlink_message_t make_command(MavlinkAddress address, std::uint8_t channel, std::uint8_t target_system,
                                      std::uint8_t target_component, std::uint8_t desired_state) {
    mavlink_message_t message{};
    std::array<std::uint8_t, 128> payload{};
    payload[0] = desired_state;
    mavlink_msg_tunnel_pack_chan(address.system_id, address.component_id, channel, &message, target_system,
                                 target_component, kCommandPayloadType, 1, payload.data());
    return message;
}

inline std::optional<std::uint8_t> decode_command(const mavlink_message_t& message) {
    if (message.msgid != MAVLINK_MSG_ID_TUNNEL) return std::nullopt;
    mavlink_tunnel_t tunnel{};
    mavlink_msg_tunnel_decode(&message, &tunnel);
    if (tunnel.payload_type != kCommandPayloadType || tunnel.payload_length != 1 || tunnel.payload[0] > kStart) {
        return std::nullopt;
    }
    return tunnel.payload[0];
}

}  // namespace plane::flight_control::terminal_protocol

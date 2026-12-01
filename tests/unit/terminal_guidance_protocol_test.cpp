#include <array>
#include <stdexcept>
#include <string>

#include "flight_control/terminal_guidance_protocol.h"

namespace {

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

mavlink_message_t status_message(std::uint8_t source_system, std::uint8_t source_component,
                                 std::uint8_t target_system, std::uint8_t target_component,
                                 std::uint16_t payload_type, std::uint8_t payload_length, std::uint8_t ready,
                                 std::uint8_t state) {
    mavlink_message_t message{};
    std::array<std::uint8_t, 128> payload{};
    payload[0] = ready;
    payload[1] = state;
    mavlink_msg_tunnel_pack(source_system, source_component, &message, target_system, target_component, payload_type,
                            payload_length, payload.data());
    return message;
}

void test_status_decode() {
    using namespace plane::flight_control;
    auto message = status_message(1, 1, 0, 0, terminal_protocol::kStatusPayloadType, 2, 1, 1);
    const auto decoded = terminal_protocol::decode_status(message, 1, 1, 245, 190);
    require(decoded && decoded->ready && decoded->state == TerminalGuidanceState::Striking,
            "广播状态解码失败");

    message = status_message(1, 1, 245, 190, terminal_protocol::kStatusPayloadType, 2, 0, 3);
    const auto directed = terminal_protocol::decode_status(message, 1, 1, 245, 190);
    require(directed && !directed->ready && directed->state == TerminalGuidanceState::Failed,
            "定向状态解码失败");

    require(!terminal_protocol::decode_status(message, 2, 1, 245, 190), "错误来源系统不得被接受");
    require(!terminal_protocol::decode_status(
                status_message(1, 1, 244, 190, terminal_protocol::kStatusPayloadType, 2, 1, 0), 1, 1, 245, 190),
            "错误目标系统不得被接受");
    require(!terminal_protocol::decode_status(
                status_message(1, 1, 0, 0, terminal_protocol::kStatusPayloadType, 1, 1, 0), 1, 1, 245, 190),
            "错误 payload_length 不得被接受");
    require(!terminal_protocol::decode_status(
                status_message(1, 1, 0, 0, terminal_protocol::kStatusPayloadType, 2, 2, 0), 1, 1, 245, 190),
            "错误 ready 不得被接受");
    require(!terminal_protocol::decode_status(
                status_message(1, 1, 0, 0, terminal_protocol::kStatusPayloadType, 2, 1, 4), 1, 1, 245, 190),
            "错误 state 不得被接受");
}

void test_command_encode() {
    using namespace plane::flight_control;
    const auto message = terminal_protocol::make_command({245, 190}, MAVLINK_COMM_0, 1, 1,
                                                         terminal_protocol::kStart);
    require(message.msgid == MAVLINK_MSG_ID_TUNNEL && message.sysid == 245 && message.compid == 190,
            "命令 MAVLink 信封错误");
    mavlink_tunnel_t tunnel{};
    mavlink_msg_tunnel_decode(&message, &tunnel);
    require(tunnel.target_system == 1 && tunnel.target_component == 1 &&
                tunnel.payload_type == terminal_protocol::kCommandPayloadType && tunnel.payload_length == 1 &&
                tunnel.payload[0] == terminal_protocol::kStart,
            "Start 命令负载错误");
    const auto decoded = terminal_protocol::decode_command(message);
    require(decoded && *decoded == terminal_protocol::kStart, "Start 命令回解失败");

    auto invalid = status_message(245, 190, 1, 1, terminal_protocol::kCommandPayloadType, 1, 0, 0);
    mavlink_tunnel_t invalid_tunnel{};
    mavlink_msg_tunnel_decode(&invalid, &invalid_tunnel);
    invalid_tunnel.payload[0] = 2;
    mavlink_msg_tunnel_encode(245, 190, &invalid, &invalid_tunnel);
    require(!terminal_protocol::decode_command(invalid), "非法 desired_state 不得被接受");
}

}  // namespace

int main() {
    test_status_decode();
    test_command_encode();
    return 0;
}

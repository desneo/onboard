#include <array>
#include <stdexcept>
#include <string>

#include "flight_control/terminal_guidance_diagnostics.h"
#include "flight_control/terminal_guidance_protocol.h"

namespace {

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

mavlink_message_t status_message(std::uint8_t source_system, std::uint8_t source_component,
                                 std::uint8_t target_system, std::uint8_t target_component,
                                 std::uint16_t payload_type, std::uint8_t payload_length, std::uint8_t ready,
                                 std::uint8_t ready_msg, std::uint8_t state) {
    mavlink_message_t message{};
    std::array<std::uint8_t, 128> payload{};
    payload[0] = ready;
    payload[1] = ready_msg;
    payload[2] = state;
    mavlink_msg_tunnel_pack(source_system, source_component, &message, target_system, target_component, payload_type,
                            payload_length, payload.data());
    return message;
}

void test_status_decode() {
    using namespace plane::flight_control;
    auto message = status_message(1, 1, 0, 0, terminal_protocol::kStatusPayloadType, 3, 1, 0x0F, 1);
    const auto decoded = terminal_protocol::decode_status(message, 1, 1, 245, 190);
    require(decoded && decoded->ready && decoded->ready_msg == 0x0F &&
                decoded->state == TerminalGuidanceState::Striking,
            "广播状态解码失败");

    message = status_message(1, 1, 245, 190, terminal_protocol::kStatusPayloadType, 3, 0, 0x05, 2);
    const auto directed = terminal_protocol::decode_status(message, 1, 1, 245, 190);
    require(directed && !directed->ready && directed->ready_msg == 0x05 &&
                directed->state == TerminalGuidanceState::Failed,
            "定向状态解码失败");

    const auto reserved_bits = terminal_protocol::decode_status(
        status_message(1, 1, 0, 0, terminal_protocol::kStatusPayloadType, 3, 0, 0xF1, 0), 1, 1, 245, 190);
    require(reserved_bits && reserved_bits->ready_msg == 0xF1 &&
                reserved_bits->state == TerminalGuidanceState::NotStarted,
            "ready_msg 保留位应保留给诊断层处理");

    require(!terminal_protocol::decode_status(message, 2, 1, 245, 190), "错误来源系统不得被接受");
    const auto other_target = terminal_protocol::decode_status(
        status_message(1, 1, 244, 190, terminal_protocol::kStatusPayloadType, 3, 1, 0x0F, 0), 1, 1, 245, 190);
    require(other_target && other_target->ready && other_target->state == TerminalGuidanceState::NotStarted,
            "一对一链路不得因 target_system 不同而丢弃合法状态帧");
    require(!terminal_protocol::decode_status(
                status_message(1, 1, 0, 0, terminal_protocol::kStatusPayloadType, 2, 1, 0x0F, 0), 1, 1, 245,
                190),
            "错误 payload_length 不得被接受");
    require(!terminal_protocol::decode_status(
                status_message(1, 1, 0, 0, terminal_protocol::kStatusPayloadType, 3, 2, 0x0F, 0), 1, 1, 245,
                190),
            "错误 ready 不得被接受");
    require(!terminal_protocol::decode_status(
                status_message(1, 1, 0, 0, terminal_protocol::kStatusPayloadType, 3, 1, 0x0F, 3), 1, 1, 245,
                190),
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

    auto invalid = status_message(245, 190, 1, 1, terminal_protocol::kCommandPayloadType, 1, 0, 0, 0);
    mavlink_tunnel_t invalid_tunnel{};
    mavlink_msg_tunnel_decode(&invalid, &invalid_tunnel);
    invalid_tunnel.payload[0] = 2;
    mavlink_msg_tunnel_encode(245, 190, &invalid, &invalid_tunnel);
    require(!terminal_protocol::decode_command(invalid), "非法 desired_state 不得被接受");
}

void test_ready_msg_text() {
    using plane::flight_control::terminal_guidance_ready_msg_text;

    require(terminal_guidance_ready_msg_text(0x00, 8.44F) ==
                "目标未识别，飞机未解锁，高度条件未满足（geoPos.height=8.4 m），遥控器打击开关未就绪",
            "ready_msg 全部未满足时的中文翻译错误");
    require(terminal_guidance_ready_msg_text(0x0F, 12.56F) ==
                "目标已识别，飞机已解锁，高度条件已满足（geoPos.height=12.6 m），遥控器打击开关已就绪",
            "ready_msg 全部满足时的中文翻译错误");
    require(terminal_guidance_ready_msg_text(0x05, std::nullopt) ==
                "目标已识别，飞机未解锁，高度条件已满足（geoPos.height=不可用），遥控器打击开关未就绪",
            "位置遥测不可用时的 ready_msg 翻译错误");
    require(terminal_guidance_ready_msg_text(0x04, -0.01F) ==
                "目标未识别，飞机未解锁，高度条件已满足（geoPos.height=0.0 m），遥控器打击开关未就绪",
            "ready_msg 高度日志应归一化负零");
}

}  // namespace

int main() {
    test_status_decode();
    test_command_encode();
    test_ready_msg_text();
    return 0;
}

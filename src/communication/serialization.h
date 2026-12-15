#pragma once

#include <string>
#include <string_view>

#include "model/message.h"

namespace plane::communication {

bool is_valid_agent_id(std::string_view agent_id);

bool to_payload(const plane::common::TaskInfo& value, std::string& out, std::string& error);
bool to_payload(const plane::common::Command& value, std::string& out, std::string& error);
bool to_payload(const plane::common::SelfCheckResult& value, std::string& out, std::string& error);
bool to_payload(const plane::common::PodCommand& value, std::string& out, std::string& error);
bool to_payload(const plane::common::PodState& value, std::string& out, std::string& error);
bool to_payload(const plane::common::MidcourseState& value, std::string& out, std::string& error);
bool to_payload(const plane::common::SystemParam& value, std::string& out, std::string& error);
bool to_payload(const plane::common::GcsTarget& value, std::string& out, std::string& error);
bool to_payload(const plane::common::Alert& value, std::string& out, std::string& error);
bool to_payload(const plane::common::AgentInfo& value, std::string& out, std::string& error);
bool to_payload(const plane::common::VehicleState& value, std::string& out, std::string& error);
bool to_payload(const plane::common::TaskState& value, std::string& out, std::string& error);
bool to_payload(const plane::common::Ack& value, std::string& out, std::string& error);

bool from_payload(const std::string& payload, plane::common::TaskInfo& out, std::string& error);
bool from_payload(const std::string& payload, plane::common::Command& out, std::string& error);
bool from_payload(const std::string& payload, plane::common::SelfCheckResult& out, std::string& error);
bool from_payload(const std::string& payload, plane::common::PodCommand& out, std::string& error);
bool from_payload(const std::string& payload, plane::common::PodState& out, std::string& error);
bool from_payload(const std::string& payload, plane::common::MidcourseState& out, std::string& error);
bool from_payload(const std::string& payload, plane::common::SystemParam& out, std::string& error);
bool from_payload(const std::string& payload, plane::common::GcsTarget& out, std::string& error);
bool from_payload(const std::string& payload, plane::common::Ack& out, std::string& error);
bool from_payload(const std::string& payload, plane::common::AgentInfo& out, std::string& error);
bool from_payload(const std::string& payload, plane::common::VehicleState& out, std::string& error);

bool encode_envelope(const plane::common::Message& message, std::string& out, std::string& error);
bool decode_envelope(const std::string& wire, plane::common::Message& out, std::string& error);

std::string message_type_to_string(plane::common::MessageType type);
bool message_type_from_string(const std::string& name, plane::common::MessageType& out);

}  // namespace plane::communication

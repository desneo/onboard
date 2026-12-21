#include "communication/serialization.h"

#include <cmath>
#include <limits>
#include <magic_enum/magic_enum.hpp>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
#include <variant>

namespace plane::communication {
namespace {

using nlohmann::json;

template <typename Number>
Number finite_or_default(Number value, Number fallback = Number{}) {
    return std::isfinite(value) ? value : fallback;
}

template <typename Number>
bool number_or_default(const json& in, const char* key, Number& out, std::string& error, Number fallback = Number{}) {
    const auto item = in.find(key);
    if (item == in.end() || item->is_null()) {
        out = fallback;
        return true;
    }
    if (!item->is_number()) {
        error = std::string(key) + " 必须为数值";
        return false;
    }
    const Number parsed = item->get<Number>();
    if (!std::isfinite(parsed)) {
        error = std::string(key) + " 必须为有限数值";
        return false;
    }
    out = parsed;
    return true;
}

json to_json(const plane::common::GeoPoint& value) {
    return json{{"latitude", finite_or_default(value.latitude)},
                {"longitude", finite_or_default(value.longitude)},
                {"height", finite_or_default(value.height)},
                {"altitude", finite_or_default(value.altitude)}};
}

bool geo_point_from_json(const json& in, plane::common::GeoPoint& out, std::string& error) {
    if (!in.is_object()) {
        error = "GeoPoint 必须为 JSON 对象";
        return false;
    }
    plane::common::GeoPoint parsed;
    if (!number_or_default<double>(in, "latitude", parsed.latitude, error) ||
        !number_or_default<double>(in, "longitude", parsed.longitude, error) ||
        !number_or_default<float>(in, "height", parsed.height, error) ||
        !number_or_default<float>(in, "altitude", parsed.altitude, error)) {
        return false;
    }
    out = parsed;
    return true;
}

bool strict_waypoint_from_json(const json& in, plane::common::GeoPoint& out, std::string& error) {
    if (!in.is_object()) {
        error = "Command.waypoints 元素必须为 JSON 对象";
        return false;
    }
    const auto lat_it = in.find("latitude");
    const auto lon_it = in.find("longitude");
    if (lat_it == in.end() || !lat_it->is_number() || lon_it == in.end() || !lon_it->is_number()) {
        error = "Command.waypoints 缺少有效 latitude 或 longitude";
        return false;
    }
    plane::common::GeoPoint parsed;
    parsed.latitude = lat_it->get<double>();
    parsed.longitude = lon_it->get<double>();
    if (!std::isfinite(parsed.latitude) || !std::isfinite(parsed.longitude) || parsed.latitude < -90.0 ||
        parsed.latitude > 90.0 || parsed.longitude < -180.0 || parsed.longitude > 180.0) {
        error = "Command.waypoints 经纬度超出有效范围";
        return false;
    }
    if (!number_or_default<float>(in, "height", parsed.height, error) ||
        !number_or_default<float>(in, "altitude", parsed.altitude, error)) {
        return false;
    }
    out = parsed;
    return true;
}

bool is_finite_geo_point(const plane::common::GeoPoint& point) {
    return std::isfinite(point.latitude) && std::isfinite(point.longitude) && std::isfinite(point.height) &&
           std::isfinite(point.altitude);
}

bool is_valid_gcs_target(const plane::common::GcsTarget& value) {
    return !value.trackId.empty() && value.timestamp_ms > 0 && std::isfinite(value.geoPos.latitude) &&
           std::isfinite(value.geoPos.longitude) && std::isfinite(value.geoPos.altitude) &&
           std::isfinite(value.geoPos.height);
}

json to_json(const plane::common::GcsTarget& value) {
    return json{{"trackId", value.trackId},
                {"geoPos", to_json(value.geoPos)},
                {"timestamp_ms", value.timestamp_ms}};
}

bool gcs_target_from_json(const json& in, plane::common::GcsTarget& out, std::string& error) {
    if (!in.is_object()) {
        error = "GcsTarget 载荷必须为 JSON 对象";
        return false;
    }
    const auto& track_id = in.at("trackId");
    const auto& geo_pos = in.at("geoPos");
    const auto& timestamp = in.at("timestamp_ms");
    if (!track_id.is_string() || !geo_pos.is_object() || !timestamp.is_number_integer()) {
        error = "GcsTarget 缺少有效 trackId、timestamp_ms 或地理位置";
        return false;
    }
    if (timestamp.is_number_unsigned() &&
        timestamp.get<std::uint64_t>() > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
        error = "GcsTarget.timestamp_ms 超出有效范围";
        return false;
    }
    const auto& latitude = geo_pos.at("latitude");
    const auto& longitude = geo_pos.at("longitude");
    const auto& altitude = geo_pos.at("altitude");
    if (!latitude.is_number() || !longitude.is_number() || !altitude.is_number()) {
        error = "GcsTarget 缺少有效 trackId、timestamp_ms 或地理位置";
        return false;
    }
    float height = 0.0F;
    if (const auto height_it = geo_pos.find("height"); height_it != geo_pos.end() && !height_it->is_null()) {
        if (!height_it->is_number()) {
            error = "GcsTarget.geoPos.height 必须为有限数值";
            return false;
        }
        height = height_it->get<float>();
        if (!std::isfinite(height)) {
            error = "GcsTarget.geoPos.height 必须为有限数值";
            return false;
        }
    }
    plane::common::GcsTarget value;
    value.trackId = track_id.get<std::string>();
    value.geoPos.latitude = latitude.get<double>();
    value.geoPos.longitude = longitude.get<double>();
    value.geoPos.height = height;
    value.geoPos.altitude = altitude.get<float>();
    value.timestamp_ms = timestamp.get<std::int64_t>();
    if (!is_valid_gcs_target(value)) {
        error = "GcsTarget 缺少有效 trackId、timestamp_ms 或地理位置";
        return false;
    }
    out = std::move(value);
    return true;
}

template <typename Enum>
bool enum_from_string(const std::string& name, Enum& out) {
    const auto value = magic_enum::enum_cast<Enum>(name);
    if (!value.has_value()) {
        return false;
    }
    out = *value;
    return true;
}

}  // namespace

bool is_valid_agent_id(std::string_view agent_id) {
    return !agent_id.empty() && agent_id.find_first_of("/*?#$") == std::string_view::npos;
}

bool to_payload(const plane::common::PodCommand& value, std::string& out, std::string& error) {
    using plane::common::PodCommandType;
    try {
        json payload{{"type", std::string(magic_enum::enum_name(value.type))}};
        switch (value.type) {
            case PodCommandType::SetRate:
                if (!std::isfinite(value.pitchRate_deg_s) || !std::isfinite(value.yawRate_deg_s)) {
                    error = "PodCommand 角速度必须为有限数值";
                    return false;
                }
                payload["pitchRate_deg_s"] = value.pitchRate_deg_s;
                payload["yawRate_deg_s"] = value.yawRate_deg_s;
                break;
            case PodCommandType::SetAngles:
                if (!std::isfinite(value.pitch_deg) || !std::isfinite(value.yaw_deg)) {
                    error = "PodCommand 角度必须为有限数值";
                    return false;
                }
                payload["pitch_deg"] = value.pitch_deg;
                payload["yaw_deg"] = value.yaw_deg;
                break;
            case PodCommandType::LockClickTarget:
                if (!std::isfinite(value.targetX) || !std::isfinite(value.targetY) || value.targetX < 0.0 ||
                    value.targetX > 1.0 || value.targetY < 0.0 || value.targetY > 1.0) {
                    error = "PodCommand.targetX/targetY 必须为 [0, 1] 范围内的有限数值";
                    return false;
                }
                payload["targetX"] = value.targetX;
                payload["targetY"] = value.targetY;
                break;
            case PodCommandType::ZeroPitch:
            case PodCommandType::ZeroYaw:
            case PodCommandType::AutoLockTarget:
            case PodCommandType::UnlockTarget:
            case PodCommandType::EnableDetection:
            case PodCommandType::DisableDetection:
            case PodCommandType::EnableElectricLock:
            case PodCommandType::DisableElectricLock:
            case PodCommandType::SwitchToWideLens:
            case PodCommandType::SwitchToTeleLens:
                break;
            default:
                error = "未知 PodCommandType";
                return false;
        }
        out = payload.dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool from_payload(const std::string& payload, plane::common::PodCommand& out, std::string& error) {
    using plane::common::PodCommandType;
    try {
        const json in = json::parse(payload);
        plane::common::PodCommand value;
        if (!enum_from_string(in.at("type").get<std::string>(), value.type)) {
            error = "未知 PodCommandType";
            return false;
        }
        auto read_number = [&](const char* key, double& number) {
            const auto it = in.find(key);
            if (it != in.end() && it->is_number()) {
                number = it->get<double>();
                if (std::isfinite(number)) {
                    return true;
                }
            }
            error = std::string("PodCommand 缺少有效数值 ") + key;
            return false;
        };
        switch (value.type) {
            case PodCommandType::SetRate:
                if (!read_number("pitchRate_deg_s", value.pitchRate_deg_s) ||
                    !read_number("yawRate_deg_s", value.yawRate_deg_s)) {
                    return false;
                }
                break;
            case PodCommandType::SetAngles:
                if (!read_number("pitch_deg", value.pitch_deg) || !read_number("yaw_deg", value.yaw_deg)) {
                    return false;
                }
                break;
            case PodCommandType::LockClickTarget:
                if (!read_number("targetX", value.targetX) || !read_number("targetY", value.targetY)) {
                    return false;
                }
                if (value.targetX < 0.0 || value.targetX > 1.0 || value.targetY < 0.0 || value.targetY > 1.0) {
                    error = "PodCommand.targetX/targetY 必须在 [0, 1] 范围内";
                    return false;
                }
                break;
            case PodCommandType::ZeroPitch:
            case PodCommandType::ZeroYaw:
            case PodCommandType::AutoLockTarget:
            case PodCommandType::UnlockTarget:
            case PodCommandType::EnableDetection:
            case PodCommandType::DisableDetection:
            case PodCommandType::EnableElectricLock:
            case PodCommandType::DisableElectricLock:
            case PodCommandType::SwitchToWideLens:
            case PodCommandType::SwitchToTeleLens:
                break;
        }
        out = value;
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool to_payload(const plane::common::PodState& value, std::string& out, std::string& error) {
    try {
        const auto seeker_type_name = magic_enum::enum_name(value.seekerType);
        if (seeker_type_name.empty()) {
            error = "未知 SeekerType";
            return false;
        }
        json fields = json::object();
        for (const auto& [name, field] : value.fields) {
            if (const auto* number = std::get_if<double>(&field); number && !std::isfinite(*number)) {
                error = "PodState.fields 包含非有限数值";
                return false;
            }
            std::visit([&](const auto& item) { fields[name] = item; }, field);
        }
        out = json{{"planeId", value.planeId},
                   {"model", value.model},
                   {"seekerType", std::string(seeker_type_name)},
                   {"connected", value.connected},
                   {"timestamp_ms", value.timestamp_ms},
                   {"fields", std::move(fields)}}
                  .dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool from_payload(const std::string& payload, plane::common::PodState& out, std::string& error) {
    try {
        const json in = json::parse(payload);
        const auto& fields = in.at("fields");
        const auto& timestamp = in.at("timestamp_ms");
        auto fits_int64 = [](const json& number) {
            return number.is_number_integer() &&
                   (!number.is_number_unsigned() ||
                    number.get<std::uint64_t>() <= static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()));
        };
        if (!fields.is_object() || !fits_int64(timestamp)) {
            error = "PodState.fields 必须为对象且 timestamp_ms 必须为整数";
            return false;
        }
        plane::common::PodState value;
        value.planeId = in.at("planeId").get<std::string>();
        value.model = in.at("model").get<std::string>();
        const std::string seeker_type = in.at("seekerType").get<std::string>();
        if (!enum_from_string(seeker_type, value.seekerType)) {
            error = "未知 SeekerType: " + seeker_type;
            return false;
        }
        value.connected = in.at("connected").get<bool>();
        value.timestamp_ms = timestamp.get<std::int64_t>();
        for (auto it = fields.begin(); it != fields.end(); ++it) {
            if (it->is_boolean()) {
                value.fields.emplace(it.key(), it->get<bool>());
            } else if (fits_int64(*it)) {
                value.fields.emplace(it.key(), it->get<std::int64_t>());
            } else if (it->is_number_float() && std::isfinite(it->get<double>())) {
                value.fields.emplace(it.key(), it->get<double>());
            } else if (it->is_string()) {
                value.fields.emplace(it.key(), it->get<std::string>());
            } else {
                error = "PodState.fields 必须使用布尔值、整数、有限浮点数或字符串";
                return false;
            }
        }
        out = std::move(value);
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool to_payload(const plane::common::AgentInfo& value, std::string& out, std::string& error) {
    try {
        const std::string_view type_name = magic_enum::enum_name(value.agentType);
        if (type_name.empty()) {
            error = "未知 AgentType";
            return false;
        }
        out = json{{"agentId", value.agentId},
                   {"agentType", std::string(type_name)},
                   {"boardIp", value.boardIp},
                   {"videoUrl", value.videoUrl},
                   {"isSim", value.isSim}}
                  .dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool from_payload(const std::string& payload, plane::common::AgentInfo& out, std::string& error) {
    try {
        const json in = json::parse(payload);
        if (!in.is_object() || in.size() != 5) {
            error = "AgentInfo 必须包含五个公共字段";
            return false;
        }
        plane::common::AgentInfo value;
        value.agentId = in.at("agentId").get<std::string>();
        if (!is_valid_agent_id(value.agentId)) {
            error = "AgentInfo.agentId 非法";
            return false;
        }
        if (!enum_from_string(in.at("agentType").get<std::string>(), value.agentType)) {
            error = "未知 AgentType";
            return false;
        }
        value.boardIp = in.at("boardIp").get<std::string>();
        value.videoUrl = in.at("videoUrl").get<std::string>();
        value.isSim = in.at("isSim").get<bool>();
        out = std::move(value);
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool to_payload(const plane::common::TaskInfo& value, std::string& out, std::string& error) {
    try {
        const std::string_view code_name = magic_enum::enum_name(value.taskCode);
        const std::string_view action_name = magic_enum::enum_name(value.taskAction);
        if (code_name.empty() || action_name.empty()) {
            error = "未知 TaskCode 或 TaskAction";
            return false;
        }
        if (value.targetHistory.size() > plane::common::kTaskTargetHistoryMaxFrames) {
            error = "TaskInfo.targetHistory 帧数超过上限 " +
                    std::to_string(plane::common::kTaskTargetHistoryMaxFrames);
            return false;
        }
        json target_history = json::array();
        for (const auto& target : value.targetHistory) {
            if (!is_valid_gcs_target(target)) {
                error = "TaskInfo.targetHistory 包含非法 GcsTarget";
                return false;
            }
            target_history.push_back(to_json(target));
        }
        out = json{{"taskId", value.taskId},
                   {"taskCode", std::string(code_name)},
                   {"targetTrackId", value.targetTrackId},
                   {"taskAction", std::string(action_name)},
                   {"targetHistory", std::move(target_history)}}
                  .dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool from_payload(const std::string& payload, plane::common::TaskInfo& out, std::string& error) {
    try {
        const json in = json::parse(payload);
        if (!in.is_object()) {
            error = "TaskInfo 载荷必须为 JSON 对象";
            return false;
        }
        plane::common::TaskInfo value;
        value.taskId = in.at("taskId").get<std::string>();
        const std::string task_code = in.at("taskCode").get<std::string>();
        if (!enum_from_string(task_code, value.taskCode)) {
            error = "未知 TaskCode: " + task_code;
            return false;
        }
        value.targetTrackId = in.value("targetTrackId", std::string{});
        if (!enum_from_string(in.at("taskAction").get<std::string>(), value.taskAction)) {
            error = "未知 TaskAction";
            return false;
        }
        if (const auto history_it = in.find("targetHistory"); history_it != in.end()) {
            if (!history_it->is_array()) {
                error = "TaskInfo.targetHistory 必须为数组";
                return false;
            }
            if (history_it->size() > plane::common::kTaskTargetHistoryMaxFrames) {
                error = "TaskInfo.targetHistory 帧数超过上限 " +
                        std::to_string(plane::common::kTaskTargetHistoryMaxFrames);
                return false;
            }
            value.targetHistory.reserve(history_it->size());
            for (const auto& item : *history_it) {
                plane::common::GcsTarget target;
                if (!gcs_target_from_json(item, target, error)) {
                    error = "TaskInfo.targetHistory 元素非法: " + error;
                    return false;
                }
                value.targetHistory.push_back(std::move(target));
            }
        }
        out = std::move(value);
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool to_payload(const plane::common::Command& value, std::string& out, std::string& error) {
    try {
        const std::string_view type_name = magic_enum::enum_name(value.type);
        if (type_name.empty()) {
            error = "未知 CommandType";
            return false;
        }
        if (!std::isfinite(value.takeoffHeight_m)) {
            error = "Command.takeoffHeight_m 必须为有限数";
            return false;
        }
        json waypoints = json::array();
        for (const auto& point : value.waypoints) {
            if (!is_finite_geo_point(point)) {
                error = "Command.waypoints 存在非有限坐标";
                return false;
            }
            waypoints.push_back(to_json(point));
        }
        out = json{{"commandId", value.commandId},
                   {"type", std::string(type_name)},
                   {"takeoffHeight_m", value.takeoffHeight_m},
                   {"waypoints", std::move(waypoints)}}
                  .dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool from_payload(const std::string& payload, plane::common::Command& out, std::string& error) {
    try {
        const json in = json::parse(payload);
        if (!in.is_object()) {
            error = "Command 载荷必须为 JSON 对象";
            return false;
        }
        plane::common::Command parsed;
        parsed.commandId = in.at("commandId").get<std::string>();
        if (!enum_from_string(in.at("type").get<std::string>(), parsed.type)) {
            error = "未知 CommandType";
            return false;
        }
        if (parsed.type == plane::common::CommandType::SelfCheck && parsed.commandId.empty()) {
            error = "SelfCheck 缺少 commandId";
            return false;
        }
        if (!number_or_default<float>(in, "takeoffHeight_m", parsed.takeoffHeight_m, error, 0.0F)) {
            return false;
        }
        if (const auto wp_it = in.find("waypoints"); wp_it != in.end() && !wp_it->is_null()) {
            if (!wp_it->is_array()) {
                error = "Command.waypoints 必须为数组";
                return false;
            }
            parsed.waypoints.reserve(wp_it->size());
            for (const auto& item : *wp_it) {
                plane::common::GeoPoint point;
                if (!strict_waypoint_from_json(item, point, error)) {
                    return false;
                }
                parsed.waypoints.push_back(point);
            }
        }
        out = std::move(parsed);
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool to_payload(const plane::common::SelfCheckResult& value, std::string& out, std::string& error) {
    try {
        out = json{{"commandId", value.commandId}, {"success", value.success}, {"detail", value.detail}}.dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool from_payload(const std::string& payload, plane::common::SelfCheckResult& out, std::string& error) {
    try {
        const json in = json::parse(payload);
        auto command_id = in.at("commandId").get<std::string>();
        if (command_id.empty()) {
            error = "SelfCheckResult 缺少 commandId";
            return false;
        }
        out = {std::move(command_id), in.at("success").get<bool>(), in.at("detail").get<std::string>()};
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool to_payload(const plane::common::SystemParam& value, std::string& out, std::string& error) {
    try {
        if (!std::isfinite(value.safeHeight_m) || value.safeHeight_m <= 0.0) {
            error = "SystemParam.safeHeight_m 必须为有限正数";
            return false;
        }
        out = json{{"safeHeight_m", value.safeHeight_m}}.dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool from_payload(const std::string& payload, plane::common::SystemParam& out, std::string& error) {
    try {
        const json in = json::parse(payload);
        if (!in.is_object()) {
            error = "SystemParam 载荷必须为 JSON 对象";
            return false;
        }
        const auto item = in.find("safeHeight_m");
        if (item == in.end() || !item->is_number()) {
            error = "SystemParam 缺少有效 safeHeight_m";
            return false;
        }
        const double safe_height_m = item->get<double>();
        if (!std::isfinite(safe_height_m) || safe_height_m <= 0.0) {
            error = "SystemParam.safeHeight_m 必须为有限正数";
            return false;
        }
        out.safeHeight_m = safe_height_m;
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool to_payload(const plane::common::GcsTarget& value, std::string& out, std::string& error) {
    try {
        if (!is_valid_gcs_target(value)) {
            error = "GcsTarget 缺少有效 trackId、timestamp_ms 或地理位置";
            return false;
        }
        out = to_json(value).dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool from_payload(const std::string& payload, plane::common::GcsTarget& out, std::string& error) {
    try {
        const json in = json::parse(payload);
        return gcs_target_from_json(in, out, error);
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool to_payload(const plane::common::Alert& value, std::string& out, std::string& error) {
    try {
        out = json{{"type", value.type}, {"detail", value.detail}}.dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool to_payload(const plane::common::Ack& value, std::string& out, std::string& error) {
    try {
        out = json{{"ackId", value.ackId}}.dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool from_payload(const std::string& payload, plane::common::Ack& out, std::string& error) {
    try {
        const json in = json::parse(payload);
        out.ackId = in.at("ackId").get<std::string>();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool to_payload(const plane::common::VehicleState& value, std::string& out, std::string& error) {
    try {
        out = json{{"planeId", value.planeId},
                   {"geoPos", to_json(value.geoPos)},
                   {"startPos", to_json(value.startPos)},
                   {"roll_deg", finite_or_default(value.roll_deg)},
                   {"pitch_deg", finite_or_default(value.pitch_deg)},
                   {"yaw_deg", finite_or_default(value.yaw_deg)},
                   {"vn_m_s", finite_or_default(value.vn_m_s)},
                   {"ve_m_s", finite_or_default(value.ve_m_s)},
                   {"vd_m_s", finite_or_default(value.vd_m_s)},
                   {"airspeed_m_s", finite_or_default(value.airspeed_m_s)},
                   {"voltage_v", finite_or_default(value.voltage_v)},
                   {"flightMode", value.flightMode},
                   {"fcLinkState", value.fcLinkState},
                   {"inair", value.inair},
                   {"currentBehaviorTree", value.currentBehaviorTree},
                   {"currentNode", value.currentNode}}
                  .dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool from_payload(const std::string& payload, plane::common::VehicleState& out, std::string& error) {
    try {
        const json in = json::parse(payload);
        if (!in.is_object()) {
            error = "VehicleState 载荷必须为 JSON 对象";
            return false;
        }
        plane::common::VehicleState parsed;
        parsed.planeId = in.at("planeId").get<std::string>();
        if (!geo_point_from_json(in.at("geoPos"), parsed.geoPos, error)) {
            return false;
        }
        if (const auto start_it = in.find("startPos"); start_it != in.end() && !start_it->is_null()) {
            if (!geo_point_from_json(*start_it, parsed.startPos, error)) {
                return false;
            }
        }
        if (!number_or_default<float>(in, "roll_deg", parsed.roll_deg, error) ||
            !number_or_default<float>(in, "pitch_deg", parsed.pitch_deg, error) ||
            !number_or_default<float>(in, "yaw_deg", parsed.yaw_deg, error) ||
            !number_or_default<float>(in, "vn_m_s", parsed.vn_m_s, error) ||
            !number_or_default<float>(in, "ve_m_s", parsed.ve_m_s, error) ||
            !number_or_default<float>(in, "vd_m_s", parsed.vd_m_s, error) ||
            !number_or_default<float>(in, "airspeed_m_s", parsed.airspeed_m_s, error) ||
            !number_or_default<float>(in, "voltage_v", parsed.voltage_v, error)) {
            return false;
        }
        parsed.flightMode = in.value("flightMode", std::string{});
        parsed.fcLinkState = in.value("fcLinkState", std::string{});
        parsed.inair = in.value("inair", false);
        parsed.currentBehaviorTree = in.value("currentBehaviorTree", std::string{});
        parsed.currentNode = in.value("currentNode", std::string{});
        out = std::move(parsed);
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool to_payload(const plane::common::TaskState& value, std::string& out, std::string& error) {
    try {
        const std::string_view status_name = magic_enum::enum_name(value.status);
        if (status_name.empty()) {
            error = "未知 TaskStatus";
            return false;
        }
        out = json{{"taskId", value.taskId},
                   {"status", std::string(status_name)},
                   {"currentBehaviorTree", value.currentBehaviorTree},
                   {"currentNode", value.currentNode}}
                  .dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool to_payload(const plane::common::MidcourseState& value, std::string& out, std::string& error) {
    try {
        constexpr std::size_t kMaxMidcourseTrajectoryPoints = 64;
        if (value.trajectory_point_count != value.trajectory_points.size()) {
            error = "MidcourseState.trajectory_point_count 与 trajectory_points 数量不一致";
            return false;
        }
        if (value.trajectory_points.size() > kMaxMidcourseTrajectoryPoints) {
            error = "MidcourseState.trajectory_points 数量超过上限 64";
            return false;
        }
        json points = json::array();
        for (const auto& point : value.trajectory_points) {
            points.push_back(
                json{{"t_s", finite_or_default(point.t_s)},
                     {"pos_ned_m", json::array({finite_or_default(point.pos_ned_m[0]),
                                                finite_or_default(point.pos_ned_m[1]),
                                                finite_or_default(point.pos_ned_m[2])})}});
        }
        out = json{{"taskId", value.taskId},
                   {"seq", value.seq},
                   {"ned_origin", to_json(value.ned_origin)},
                   {"target_age_s", finite_or_default(value.target_age_s)},
                   {"phase", value.phase},
                   {"handover_feasible", value.handover_feasible},
                   {"handover_geo", to_json(value.handover_geo)},
                   {"handover_vel_ned_m_s",
                    json::array({finite_or_default(value.handover_vel_ned_m_s[0]),
                                 finite_or_default(value.handover_vel_ned_m_s[1]),
                                 finite_or_default(value.handover_vel_ned_m_s[2])})},
                   {"handover_t_h_s", finite_or_default(value.handover_t_h_s)},
                   {"eta_s", finite_or_default(value.eta_s, -1.0)},
                   {"handover_ready", value.handover_ready},
                   {"trajectory_kind", value.trajectory_kind},
                   {"trajectory_id", value.trajectory_id},
                   {"trajectory_t_s", finite_or_default(value.trajectory_t_s)},
                   {"trajectory_duration_s", finite_or_default(value.trajectory_duration_s)},
                   {"trajectory_point_count", value.trajectory_point_count},
                   {"trajectory_points", std::move(points)}}
                  .dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool from_payload(const std::string& payload, plane::common::MidcourseState& out, std::string& error) {
    try {
        const json in = json::parse(payload);
        if (!in.is_object()) {
            error = "MidcourseState 载荷必须为 JSON 对象";
            return false;
        }
        auto read_uint = [&](const char* key, std::uint64_t max_value, std::uint64_t& number) -> bool {
            const auto& item = in.at(key);
            if (!item.is_number_integer()) {
                error = std::string("MidcourseState.") + key + " 必须为非负整数";
                return false;
            }
            if (item.is_number_unsigned()) {
                const auto v = item.get<std::uint64_t>();
                if (v > max_value) {
                    error = std::string("MidcourseState.") + key + " 超出取值范围";
                    return false;
                }
                number = v;
                return true;
            }
            const auto v = item.get<std::int64_t>();
            if (v < 0 || static_cast<std::uint64_t>(v) > max_value) {
                error = std::string("MidcourseState.") + key + " 超出取值范围";
                return false;
            }
            number = static_cast<std::uint64_t>(v);
            return true;
        };
        auto read_finite = [&](const json& obj, const char* key, double& number) -> bool {
            const auto& item = obj.at(key);
            if (!item.is_number()) {
                error = std::string("MidcourseState.") + key + " 必须为有限数值";
                return false;
            }
            number = item.get<double>();
            if (!std::isfinite(number)) {
                error = std::string("MidcourseState.") + key + " 必须为有限数值";
                return false;
            }
            return true;
        };
        auto read_vec3 = [&](const json& item, const char* key, std::array<double, 3>& vec) -> bool {
            if (!item.is_array() || item.size() != 3) {
                error = std::string("MidcourseState.") + key + " 必须为 3 元数值数组";
                return false;
            }
            for (std::size_t i = 0; i < 3; ++i) {
                if (!item[i].is_number()) {
                    error = std::string("MidcourseState.") + key + " 必须为 3 元有限数值数组";
                    return false;
                }
                const double v = item[i].get<double>();
                if (!std::isfinite(v)) {
                    error = std::string("MidcourseState.") + key + " 必须为 3 元有限数值数组";
                    return false;
                }
                vec[i] = v;
            }
            return true;
        };

        plane::common::MidcourseState value;
        const auto& task_id = in.at("taskId");
        if (!task_id.is_string()) {
            error = "MidcourseState.taskId 必须为字符串";
            return false;
        }
        value.taskId = task_id.get<std::string>();
        std::uint64_t seq = 0;
        std::uint64_t trajectory_id = 0;
        std::uint64_t point_count = 0;
        constexpr std::uint64_t kMaxMidcourseTrajectoryPoints = 64;
        if (!read_uint("seq", std::numeric_limits<std::uint32_t>::max(), seq) ||
            !read_uint("trajectory_id", std::numeric_limits<std::uint32_t>::max(), trajectory_id) ||
            !read_uint("trajectory_point_count", kMaxMidcourseTrajectoryPoints, point_count)) {
            return false;
        }
        value.seq = static_cast<std::uint32_t>(seq);
        value.trajectory_id = static_cast<std::uint32_t>(trajectory_id);
        value.trajectory_point_count = static_cast<std::uint16_t>(point_count);

        const auto& ned_origin = in.at("ned_origin");
        const auto& handover_geo = in.at("handover_geo");
        if (!ned_origin.is_object() || !handover_geo.is_object()) {
            error = "MidcourseState.ned_origin 与 handover_geo 必须为对象";
            return false;
        }
        if (!geo_point_from_json(ned_origin, value.ned_origin, error) ||
            !geo_point_from_json(handover_geo, value.handover_geo, error)) {
            return false;
        }

        if (!read_finite(in, "target_age_s", value.target_age_s) ||
            !read_vec3(in.at("handover_vel_ned_m_s"), "handover_vel_ned_m_s", value.handover_vel_ned_m_s) ||
            !read_finite(in, "handover_t_h_s", value.handover_t_h_s) ||
            !read_finite(in, "eta_s", value.eta_s) ||
            !read_finite(in, "trajectory_t_s", value.trajectory_t_s) ||
            !read_finite(in, "trajectory_duration_s", value.trajectory_duration_s)) {
            return false;
        }

        const auto& phase = in.at("phase");
        const auto& trajectory_kind = in.at("trajectory_kind");
        const auto& handover_feasible = in.at("handover_feasible");
        const auto& handover_ready = in.at("handover_ready");
        if (!phase.is_string() || !trajectory_kind.is_string() || !handover_feasible.is_boolean() ||
            !handover_ready.is_boolean()) {
            error = "MidcourseState 枚举或布尔字段类型无效";
            return false;
        }
        value.phase = phase.get<std::string>();
        value.trajectory_kind = trajectory_kind.get<std::string>();
        value.handover_feasible = handover_feasible.get<bool>();
        value.handover_ready = handover_ready.get<bool>();

        const auto& points = in.at("trajectory_points");
        if (!points.is_array() || points.size() != value.trajectory_point_count) {
            error = "MidcourseState.trajectory_points 必须为数组且长度与 trajectory_point_count 一致";
            return false;
        }
        value.trajectory_points.reserve(points.size());
        for (const auto& item : points) {
            if (!item.is_object()) {
                error = "MidcourseState.trajectory_points 元素必须为对象";
                return false;
            }
            double t_s = 0.0;
            std::array<double, 3> pos{};
            if (!read_finite(item, "t_s", t_s) || !read_vec3(item.at("pos_ned_m"), "pos_ned_m", pos)) {
                return false;
            }
            const float tf = static_cast<float>(t_s);
            const float px = static_cast<float>(pos[0]);
            const float py = static_cast<float>(pos[1]);
            const float pz = static_cast<float>(pos[2]);
            if (!std::isfinite(tf) || !std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
                error = "MidcourseState.trajectory_points 窄化后超出有限浮点范围";
                return false;
            }
            value.trajectory_points.push_back(plane::common::TrajectoryPoint{tf, {px, py, pz}});
        }
        out = std::move(value);
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool encode_envelope(const plane::common::Message& message, std::string& out, std::string& error) {
    const std::string type_name = message_type_to_string(message.type);
    if (type_name.empty()) {
        error = "未知 MessageType";
        return false;
    }
    try {
        const json envelope{{"senderId", message.senderId},
                            {"messageId", message.messageId},
                            {"type", type_name},
                            {"payload", message.payload}};
        out = envelope.dump();
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

bool decode_envelope(const std::string& wire, plane::common::Message& out, std::string& error) {
    try {
        const json envelope = json::parse(wire);
        if (!envelope.is_object()) {
            error = "信封必须为 JSON 对象";
            return false;
        }
        plane::common::Message parsed;
        parsed.senderId = envelope.at("senderId").get<std::string>();
        parsed.messageId = envelope.at("messageId").get<std::string>();
        const std::string type_name = envelope.at("type").get<std::string>();
        if (!message_type_from_string(type_name, parsed.type)) {
            error = "未知 MessageType: " + type_name;
            return false;
        }
        parsed.payload = envelope.at("payload").get<std::string>();
        out = std::move(parsed);
        return true;
    } catch (const json::exception& e) {
        error = e.what();
        return false;
    }
}

std::string message_type_to_string(plane::common::MessageType type) { return std::string(magic_enum::enum_name(type)); }

bool message_type_from_string(const std::string& name, plane::common::MessageType& out) {
    return enum_from_string(name, out);
}

}  // namespace plane::communication

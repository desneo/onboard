#include "core/config.h"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <sys/un.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <unordered_map>
#include <utility>

namespace plane::core {
namespace {

std::string trim(const std::string& text) {
    const auto begin = text.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos) {
        return {};
    }
    const auto end = text.find_last_not_of(" \t\r\n");
    return text.substr(begin, end - begin + 1);
}

bool parse_bool(const std::string& value) {
    return value == "1" || value == "true" || value == "True" || value == "on";
}

int parse_positive_int(std::string_view value) {
    int number = 0;
    const auto end = value.data() + value.size();
    const auto result = std::from_chars(value.data(), end, number);
    return result.ec == std::errc{} && result.ptr == end && number > 0 ? number : 0;
}

bool parse_non_negative_int(std::string_view value, int& out) {
    int number = 0;
    const auto end = value.data() + value.size();
    const auto result = std::from_chars(value.data(), end, number);
    if (result.ec != std::errc{} || result.ptr != end || number < 0) {
        return false;
    }
    out = number;
    return true;
}

bool parse_finite_double(const std::string& value, double& out) {
    if (value.empty()) {
        return false;
    }
    try {
        std::size_t consumed = 0;
        const double parsed = std::stod(value, &consumed);
        if (consumed != value.size() || !std::isfinite(parsed)) {
            return false;
        }
        out = parsed;
        return true;
    } catch (const std::invalid_argument&) {
        return false;
    } catch (const std::out_of_range&) {
        return false;
    }
}

std::vector<std::string> get_local_ipv4_addresses() {
    ifaddrs* interfaces = nullptr;
    if (getifaddrs(&interfaces) != 0) {
        throw std::system_error(errno, std::generic_category(), "枚举本机 IPv4 网卡失败");
    }
    const std::unique_ptr<ifaddrs, decltype(&freeifaddrs)> guard(interfaces, freeifaddrs);
    std::vector<std::string> addresses;
    for (const auto* entry = interfaces; entry != nullptr; entry = entry->ifa_next) {
        if (entry->ifa_addr == nullptr || entry->ifa_addr->sa_family != AF_INET ||
            (entry->ifa_flags & IFF_UP) == 0 || (entry->ifa_flags & IFF_LOOPBACK) != 0) {
            continue;
        }
        const auto* address = reinterpret_cast<const sockaddr_in*>(entry->ifa_addr);
        char buffer[INET_ADDRSTRLEN];
        if (inet_ntop(AF_INET, &address->sin_addr, buffer, sizeof(buffer)) != nullptr) {
            addresses.emplace_back(buffer);
        }
    }
    return addresses;
}

using IniOptions = std::unordered_map<std::string, std::string>;

std::string section_name(const std::string& line) {
    if (line.size() < 3 || line.back() != ']') {
        return {};
    }
    return trim(line.substr(1, line.size() - 2));
}

std::unordered_map<std::string, IniOptions> read_profile(const std::string& path) {
    std::ifstream file(path);
    if (!file.is_open()) {
        throw std::runtime_error("无法打开文件");
    }
    std::unordered_map<std::string, IniOptions> entries;
    std::string section;
    std::string line;
    int line_number = 0;
    while (std::getline(file, line)) {
        ++line_number;
        line = trim(line);
        if (line.empty() || line.front() == '#' || line.front() == ';') {
            continue;
        }
        if (line.front() == '[') {
            section = section_name(line);
            if (section.empty() || section.find_first_of("/*?#$[] \t") != std::string::npos) {
                throw std::runtime_error("配置节名无效，行号=" + std::to_string(line_number));
            }
            if (!entries.try_emplace(section).second) {
                throw std::runtime_error("配置节重复: [" + section + "]");
            }
            continue;
        }
        const auto separator = line.find('=');
        if (section.empty() || separator == std::string::npos) {
            throw std::runtime_error("无法解析配置项，行号=" + std::to_string(line_number));
        }
        const auto key = trim(line.substr(0, separator));
        if (key.empty() || !entries.at(section).emplace(key, trim(line.substr(separator + 1))).second) {
            throw std::runtime_error("配置键为空或重复，行号=" + std::to_string(line_number));
        }
    }
    if (file.bad()) {
        throw std::runtime_error("读取文件失败");
    }
    return entries;
}

std::string profile_value(const IniOptions& options, const std::string& key) {
    const auto it = options.find(key);
    return it == options.end() ? std::string{} : it->second;
}

void require_ini_section(const std::string& path, std::string_view expected_section, std::string_view label) {
    std::ifstream file(path);
    if (!file.is_open()) {
        throw std::runtime_error("读取" + std::string(label) + "失败: path=" + path + " 无法打开文件");
    }
    bool found = false;
    std::string line;
    int line_number = 0;
    while (std::getline(file, line)) {
        ++line_number;
        if (line_number == 1 && line.size() >= 3 && static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB && static_cast<unsigned char>(line[2]) == 0xBF) {
            line.erase(0, 3);
        }
        line = trim(line);
        if (line.empty() || line.front() == '#' || line.front() == ';') {
            continue;
        }
        if (line.front() != '[') {
            continue;
        }
        const auto close = line.find(']');
        if (close == std::string::npos) {
            throw std::runtime_error(std::string(label) + "配置节缺少 ']': path=" + path +
                                     " 行号=" + std::to_string(line_number));
        }
        const std::string trailing = trim(line.substr(close + 1));
        if (!trailing.empty() && trailing.front() != '#' && trailing.front() != ';') {
            throw std::runtime_error(std::string(label) + "配置节格式无效: path=" + path +
                                     " 行号=" + std::to_string(line_number));
        }
        const std::string current = trim(line.substr(1, close - 1));
        if (current.empty()) {
            throw std::runtime_error(std::string(label) + "配置节名为空: path=" + path +
                                     " 行号=" + std::to_string(line_number));
        }
        if (current == expected_section) {
            found = true;
        }
    }
    if (file.bad()) {
        throw std::runtime_error("读取" + std::string(label) + "失败: path=" + path);
    }
    if (!found) {
        throw std::runtime_error(std::string(label) + "缺少 [" + std::string(expected_section) +
                                 "] 章节: path=" + path);
    }
}

bool profile_bool(const IniOptions& options, const std::string& key, bool default_value) {
    const auto it = options.find(key);
    if (it == options.end()) {
        return default_value;
    }
    if (it->second == "true") {
        return true;
    }
    if (it->second == "false") {
        return false;
    }
    throw std::runtime_error(key + " 只允许 true 或 false");
}

bool is_unicast_ipv4(const std::string& text) {
    in_addr address{};
    if (inet_pton(AF_INET, text.c_str(), &address) != 1) {
        return false;
    }
    const auto first_octet = ntohl(address.s_addr) >> 24;
    return first_octet != 0 && first_octet != 127 && first_octet < 224;
}

bool is_supported_serial_baud(int baud) {
    static constexpr std::array kSupportedBauds{
        50,      75,      110,     134,     150,     200,     300,     600,
        1200,    1800,    2400,    4800,    9600,    19200,   38400,   57600,
        115200,  230400,  460800,  500000,  576000,  921600,  1000000, 1152000,
        1500000, 2000000, 2500000, 3000000, 3500000, 4000000,
    };
    return std::find(kSupportedBauds.begin(), kSupportedBauds.end(), baud) != kSupportedBauds.end();
}

bool valid_pod_status_forward_url(const std::string& url) {
    const auto scheme_end = url.find("://");
    const auto number_start = url.rfind(':');
    if (scheme_end == std::string::npos || number_start < scheme_end + 3 ||
        url.find_first_of(" \t\r\n") != std::string::npos) {
        return false;
    }
    const auto scheme = url.substr(0, scheme_end);
    const auto address = url.substr(scheme_end + 3, number_start - scheme_end - 3);
    const int number = parse_positive_int(std::string_view(url).substr(number_start + 1));
    if (scheme == "udp") {
        return number > 0 && number <= 65535 && is_unicast_ipv4(address);
    }
    if (scheme == "serial") {
        return !address.empty() && address.front() == '/' &&
               address.find_first_of("\\?#@") == std::string::npos && is_supported_serial_baud(number);
    }
    return false;
}

struct FlightEndpoint {
    std::string serial_device;
    int serial_baud = 0;
};

FlightEndpoint parse_flight_url(const std::string& url, const std::string& plane_id) {
    const auto scheme_end = url.find("://");
    const auto number_start = url.rfind(':');
    if (scheme_end != std::string::npos && number_start >= scheme_end + 3 &&
        url.find_first_of(" \t\r\n") == std::string::npos) {
        const auto scheme = url.substr(0, scheme_end);
        const auto address = url.substr(scheme_end + 3, number_start - scheme_end - 3);
        const int number = parse_positive_int(std::string_view(url).substr(number_start + 1));
        if (scheme == "serial" && !address.empty() && address.front() == '/' && number > 0) {
            return {address, number};
        }
        if ((scheme == "udp" || scheme == "udpin" || scheme == "udpout") &&
            (scheme != "udpout" || !address.empty()) && address.find_first_of("/\\?#@") == std::string::npos &&
            number > 0 && number <= 65535) {
            return {};
        }
    }
    throw std::runtime_error("fc_url 无效，plane_id=" + plane_id);
}

std::string zenoh_tcp_endpoint(const std::string& ip) {
    return "tcp/" + ip + ":7447";
}

std::vector<std::string> parse_groundstation_ips(const std::string& raw,
                                                 const std::map<std::uint32_t, std::string>& board_ips) {
    std::vector<std::string> result;
    if (raw.empty()) {
        return result;
    }
    std::set<std::uint32_t> seen;
    std::size_t begin = 0;
    while (true) {
        const std::size_t comma = raw.find(',', begin);
        const std::string item =
            trim(comma == std::string::npos ? raw.substr(begin) : raw.substr(begin, comma - begin));
        if (item.empty()) {
            throw std::runtime_error("groundstation.ip 包含空项: " + raw);
        }
        in_addr address{};
        const bool valid_ip = inet_pton(AF_INET, item.c_str(), &address) == 1;
        const auto ipv4 = ntohl(address.s_addr);
        const auto first_octet = ipv4 >> 24;
        if (!valid_ip || first_octet == 0 || first_octet == 127 || first_octet >= 224) {
            throw std::runtime_error("groundstation.ip 须为有效的单播 IPv4: " + item);
        }
        if (!seen.insert(ipv4).second) {
            throw std::runtime_error("groundstation.ip 重复: " + item);
        }
        if (board_ips.count(ipv4) != 0) {
            throw std::runtime_error("groundstation.ip 与 board_ip 重复: " + item);
        }
        result.push_back(item);
        if (comma == std::string::npos) {
            break;
        }
        begin = comma + 1;
    }
    return result;
}

void apply_profile(const std::string& path, const std::vector<std::string>& local_addresses, AppConfig& config) {
    auto entries = read_profile(path);
    const auto groundstation = entries.extract("groundstation");
    std::string groundstation_raw;
    if (!groundstation.empty()) {
        for (const auto& [key, value] : groundstation.mapped()) {
            if (key != "ip") {
                throw std::runtime_error("groundstation 不支持未知配置项: " + key);
            }
            groundstation_raw = value;
        }
    }
    std::map<std::uint32_t, std::string> board_ips;
    std::string matched_id;
    for (const auto& [plane_id, options] : entries) {
        const auto board_ip = profile_value(options, "board_ip");
        in_addr address{};
        if (inet_pton(AF_INET, board_ip.c_str(), &address) != 1) {
            throw std::runtime_error("board_ip 无效，plane_id=" + plane_id);
        }
        if (!board_ips.emplace(ntohl(address.s_addr), board_ip).second) {
            throw std::runtime_error("board_ip 重复: " + board_ip);
        }

        const auto fc_url = profile_value(options, "fc_url");
        const auto endpoint = parse_flight_url(fc_url, plane_id);
        const bool pod_status_forward_enabled = profile_bool(options, "pod_status_forward_enabled", false);
        const auto pod_status_forward_url = profile_value(options, "pod_status_forward_url");
        if (pod_status_forward_enabled && !valid_pod_status_forward_url(pod_status_forward_url)) {
            throw std::runtime_error("pod_status_forward_url 无效，plane_id=" + plane_id);
        }
        if (std::find(local_addresses.begin(), local_addresses.end(), board_ip) == local_addresses.end()) {
            continue;
        }
        if (!matched_id.empty()) {
            throw std::runtime_error("本机 IPv4 命中多个飞机 ID: " + matched_id + "、" + plane_id);
        }
        matched_id = plane_id;
        config.plane_id = plane_id;
        config.board_ip = board_ip;
        config.pod_local_ip = profile_value(options, "pod_local_ip");
        config.pod_model = profile_value(options, "pod_model");
        config.pod_video_url = profile_value(options, "pod_video_url");
        config.pod_control_url = profile_value(options, "pod_control_url");
        config.pod_status_forward_enabled = pod_status_forward_enabled;
        config.pod_status_forward_url = pod_status_forward_url;
        if (endpoint.serial_device.empty()) {
            config.fc_link_type = "udp";
            config.fc_udp_url = fc_url;
            config.fc_serial_device.clear();
            config.fc_serial_baud = 0;
        } else {
            config.fc_link_type = "serial";
            config.fc_udp_url.clear();
            config.fc_serial_device = endpoint.serial_device;
            config.fc_serial_baud = endpoint.serial_baud;
        }
    }
    std::string zenoh_connect;
    for (const auto& station_ip : parse_groundstation_ips(groundstation_raw, board_ips)) {
        if (!zenoh_connect.empty()) {
            zenoh_connect += ',';
        }
        zenoh_connect += zenoh_tcp_endpoint(station_ip);
    }
    if (matched_id.empty()) {
        throw std::runtime_error("本机 IPv4 未匹配任何飞机");
    }
    for (const auto& [address, ip] : board_ips) {
        if (ip == config.board_ip) {
            continue;
        }
        if (!zenoh_connect.empty()) {
            zenoh_connect += ',';
        }
        zenoh_connect += zenoh_tcp_endpoint(ip);
    }
    config.zenoh_listen = zenoh_tcp_endpoint(config.board_ip);
    config.zenoh_connect = std::move(zenoh_connect);
    SPDLOG_INFO("部署预置已匹配: profile={} plane_id={} board_ip={} pod_model={}", path, config.plane_id,
                config.board_ip, config.pod_model);
}

std::string canonical_key(const std::string& section, const std::string& key) {
    static const std::unordered_map<std::string, std::string> keys = {
        {"system.safe_height_m", "safe_height_m"},
        {"system.log_dir", "log_dir"},
        {"logging.flush_interval_ms", "log_flush_interval_ms"},
        {"logging.level", "log_level"},
        {"camera.pod_state_report_hz", "pod_state_report_hz"},
        {"system.state_report_period_ms", "state_report_period_ms"},
        {"communication.zenoh_config_file", "zenoh_config_file"},
        {"communication.debug_log", "debug_zenoh_log"},
        {"communication.ack_timeout_ms", "comm_ack_timeout_ms"},
        {"communication.ack_max_retries", "comm_ack_max_retries"},
        {"communication.rx_queue_max", "comm_rx_queue_max"},
        {"flight_control.heartbeat_timeout_ms", "fc_heartbeat_timeout_ms"},
        {"flight_control.telemetry_rate_hz", "fc_telemetry_rate_hz"},
        {"flight_control.high_rate_attitude_hz", "fc_high_rate_attitude_hz"},
        {"flight_control.route_speed_m_s", "fc_route_speed_m_s"},
        {"flight_control.smooth_hover_enter_xy_speed_m_s", "fc_smooth_hover_enter_xy_speed_m_s"},
        {"flight_control.smooth_hover_enter_z_speed_m_s", "fc_smooth_hover_enter_z_speed_m_s"},
        {"flight_control.smooth_hover_enter_tilt_deg", "fc_smooth_hover_enter_tilt_deg"},
        {"flight_control.smooth_hover_exit_xy_speed_m_s", "fc_smooth_hover_exit_xy_speed_m_s"},
        {"flight_control.smooth_hover_exit_z_speed_m_s", "fc_smooth_hover_exit_z_speed_m_s"},
        {"flight_control.smooth_hover_exit_tilt_deg", "fc_smooth_hover_exit_tilt_deg"},
        {"flight_control.smooth_hover_settle_ms", "fc_smooth_hover_settle_ms"},
        {"flight_control.smooth_hover_decel_xy_m_s2", "fc_smooth_hover_decel_xy_m_s2"},
        {"flight_control.smooth_hover_decel_descent_m_s2", "fc_smooth_hover_decel_descent_m_s2"},
        {"flight_control.smooth_hover_decel_climb_m_s2", "fc_smooth_hover_decel_climb_m_s2"},
        {"flight_control.smooth_hover_max_duration_ms", "fc_smooth_hover_max_duration_ms"},
        {"flight_control.rc_smooth_takeover_enabled", "fc_rc_smooth_takeover_enabled"},
        {"flight_control.rc_smooth_takeover_channel", "fc_rc_smooth_takeover_channel"},
        {"flight_control.rc_smooth_takeover_high_us", "fc_rc_smooth_takeover_high_us"},
        {"flight_control.rc_smooth_takeover_low_us", "fc_rc_smooth_takeover_low_us"},
        {"flight_control.rc_smooth_takeover_debounce_ms", "fc_rc_smooth_takeover_debounce_ms"},
        {"flight_control.gps_time_sync_enabled", "fc_gps_time_sync_enabled"},
        {"flight_control.gps_time_sync_sock_path", "fc_gps_time_sync_sock_path"},
        {"flight_control.gps_time_sync_rate_hz", "fc_gps_time_sync_rate_hz"},
        {"behavior_tree.tree_update_rate_hz", "bt_update_rate_hz"},
        {"behavior_tree.node_timeout_ms", "bt_node_timeout_ms"},
        {"behavior_tree.mission_start_timeout_ms", "bt_mission_start_timeout_ms"},
        {"behavior_tree.height_adjust_tolerance_m", "bt_height_adjust_tolerance_m"},
        {"safety.alert_voltage_threshold_v", "alert_voltage_threshold_v"},
        {"geofence.enabled", "geofence_enabled"},
        {"geofence.max_height_m", "geofence_max_height_m"},
        {"anti-uav.guidance_mode", "anti_uav_guidance_mode"},
        {"midcourse.init_timeout_ms", "midcourse_init_timeout_ms"},
        {"midcourse.target_history_size", "midcourse_target_history_size"},
        {"midcourse.target_timeout_ms", "midcourse_target_timeout_ms"},
        {"midcourse.handover_signal", "midcourse_handover_signal"},
        {"midcourse.reattack_following_on_failure", "midcourse_reattack_following_on_failure"},
        {"midcourse.enter_on_handover", "midcourse_enter_on_handover"},
        {"midcourse.algorithm_config_file", "midcourse_config_file"},
        {"px4_terminal.status_validity_ms", "px4_terminal_status_validity_ms"},
        {"px4_terminal.start_timeout_ms", "px4_terminal_start_timeout_ms"},
        {"px4_terminal.status_timeout_ms", "px4_terminal_status_timeout_ms"},
        {"px4_terminal.stop_timeout_ms", "px4_terminal_stop_timeout_ms"},
        {"e2e.config_file", "e2e_config_file"},
        {"e2e.auto_track_distance_m", "e2e_auto_track_distance_m"},
        {"e2e.timeout_ms", "e2e_timeout_ms"},
        {"e2e.terminal_timeout_ms", "e2e_terminal_timeout_ms"},
        {"e2e.optical_loss_timeout_ms", "e2e_optical_loss_timeout_ms"},
        {"e2e.warmup_duration_ms", "e2e_warmup_duration_ms"},
        {"e2e.v_max_m_s", "e2e_v_max_m_s"},
        {"e2e.gaze_assist_enable", "e2e_gaze_assist_enable"},
        {"e2e.caged_pitch_deg", "e2e_caged_pitch_deg"},
        {"onboard_terminal.config_dir", "onboard_terminal_config_dir"},
        {"onboard_terminal.control_rate_hz", "onboard_terminal_control_rate_hz"},
        {"onboard_terminal.timeout_ms", "onboard_terminal_timeout_ms"},
    };
    const std::string qualified = section + "." + key;
    const auto it = keys.find(qualified);
    return it == keys.end() ? qualified : it->second;
}

/// 仿真飞机判定：udp 链路且 fc_udp_url 使用当前 SITL 端口或兼容的旧端口。
bool detect_is_simulation(const AppConfig& config) {
    if (config.fc_link_type != "udp") {
        return false;
    }
    const std::size_t sep = config.fc_udp_url.find_last_of(':');
    if (sep == std::string::npos) {
        return false;
    }
    const int port = parse_positive_int(std::string_view(config.fc_udp_url).substr(sep + 1));
    return (port >= 14580 && port <= 14589) || (port >= 14280 && port <= 14289);
}

std::string read_main_config(const std::string& path, AppConfig& out, bool& onboard_terminal_dir_configured) {
    std::ifstream file(path);
    if (!file.is_open()) {
        throw std::runtime_error("无法打开文件");
    }

    std::string profile;
    bool profile_configured = false;
    bool seeker_dir_configured = false;
    bool midcourse_config_configured = false;
    bool e2e_config_configured = false;
    onboard_terminal_dir_configured = false;
    bool log_level_configured = false;
    std::string line;
    std::string section;
    while (std::getline(file, line)) {
        line = trim(line);
        if (line.empty() || line.front() == '#' || line.front() == ';') {
            continue;
        }
        if (line.front() == '[') {
            section = section_name(line);
            if (section.empty()) {
                throw std::runtime_error("无法解析配置节: " + line);
            }
            if (section == "midcourse_algorithm") {
                throw std::invalid_argument(
                    "不支持配置节 [midcourse_algorithm]，请通过 midcourse.algorithm_config_file 指定算法配置文件");
            }
            if (section == "terminal_algorithm") {
                throw std::invalid_argument(
                    "不支持配置节 [terminal_algorithm]，请通过 onboard_terminal.config_dir 指定分档配置目录");
            }
            continue;
        }
        const auto pos = line.find('=');
        if (pos == std::string::npos || section.empty()) {
            throw std::runtime_error("无法解析配置项: " + line);
        }
        const std::string raw_key = trim(line.substr(0, pos));
        const std::string value = trim(line.substr(pos + 1));
        if (section == "deployment" && raw_key == "profile") {
            if (profile_configured) {
                throw std::runtime_error("deployment.profile 重复");
            }
            profile = value;
            profile_configured = true;
            continue;
        }
        if (section == "deployment" && raw_key == "seeker_config_dir") {
            if (seeker_dir_configured) {
                throw std::runtime_error("deployment.seeker_config_dir 重复");
            }
            if (value.empty()) {
                throw std::invalid_argument("deployment.seeker_config_dir 不能为空");
            }
            out.seeker_config_dir = value;
            seeker_dir_configured = true;
            continue;
        }
        if (section == "deployment" && raw_key == "gimbal_config_file") {
            throw std::invalid_argument("不支持配置项 deployment.gimbal_config_file，请使用 deployment.seeker_config_dir");
        }
        const std::string key = canonical_key(section, raw_key);
        if (key == "safe_height_m") {
            double safe_height_m = 0.0;
            if (!parse_finite_double(value, safe_height_m) || safe_height_m <= 0.0) {
                throw std::invalid_argument("system.safe_height_m 必须为有限正数");
            }
            out.system_param.safeHeight_m = safe_height_m;
        } else if (key == "log_dir") {
            out.log_dir = value;
        } else if (key == "log_flush_interval_ms") {
            const int interval_ms = parse_positive_int(value);
            if (interval_ms == 0) {
                throw std::invalid_argument("logging.flush_interval_ms 必须为正整数");
            }
            out.log_flush_interval_ms = interval_ms;
        } else if (key == "log_level") {
            if (log_level_configured) {
                throw std::invalid_argument("logging.level 重复");
            }
            spdlog::level::level_enum level;
            if (!parse_log_level(value, level)) {
                throw std::invalid_argument("logging.level 非法: " + value);
            }
            out.log_level = level;
            log_level_configured = true;
        } else if (key == "state_report_period_ms") {
            const int period_ms = parse_positive_int(value);
            if (period_ms == 0) {
                throw std::invalid_argument("system.state_report_period_ms 必须为正整数");
            }
            out.state_report_period_ms = period_ms;
        } else if (key == "pod_state_report_hz") {
            const int rate_hz = parse_positive_int(value);
            if (rate_hz == 0) {
                throw std::invalid_argument("camera.pod_state_report_hz 必须为正整数");
            }
            out.pod_state_report_hz = rate_hz;
        } else if (key == "zenoh_config_file") {
            out.zenoh_config_file = value;
        } else if (key == "debug_zenoh_log") {
            out.debug_zenoh_log = parse_bool(value);
        } else if (key == "comm_ack_timeout_ms") {
            const int timeout_ms = parse_positive_int(value);
            if (timeout_ms == 0) {
                throw std::invalid_argument("communication.ack_timeout_ms 必须为正整数");
            }
            out.comm_ack_timeout_ms = timeout_ms;
        } else if (key == "comm_ack_max_retries") {
            int retries = 0;
            if (!parse_non_negative_int(value, retries)) {
                throw std::invalid_argument("communication.ack_max_retries 必须为非负整数");
            }
            out.comm_ack_max_retries = retries;
        } else if (key == "comm_rx_queue_max") {
            const int queue_max = parse_positive_int(value);
            if (queue_max == 0) {
                throw std::invalid_argument("communication.rx_queue_max 必须为正整数");
            }
            out.comm_rx_queue_max = queue_max;
        } else if (key == "fc_heartbeat_timeout_ms") {
            const int timeout_ms = parse_positive_int(value);
            if (timeout_ms == 0) {
                throw std::invalid_argument("flight_control.heartbeat_timeout_ms 必须为正整数");
            }
            out.fc_heartbeat_timeout_ms = timeout_ms;
        } else if (key == "fc_telemetry_rate_hz") {
            const int rate_hz = parse_positive_int(value);
            if (rate_hz == 0) {
                throw std::invalid_argument("flight_control.telemetry_rate_hz 必须为正整数");
            }
            out.fc_telemetry_rate_hz = rate_hz;
        } else if (key == "fc_high_rate_attitude_hz") {
            const int rate_hz = parse_positive_int(value);
            if (rate_hz == 0) {
                throw std::invalid_argument("flight_control.high_rate_attitude_hz 必须为正整数");
            }
            out.fc_high_rate_attitude_hz = rate_hz;
        } else if (key == "fc_route_speed_m_s") {
            double speed = 0.0;
            if (!parse_finite_double(value, speed) || speed <= 0.0) {
                throw std::invalid_argument("flight_control.route_speed_m_s 必须为有限正数");
            }
            out.fc_route_speed_m_s = speed;
        } else if (key == "fc_smooth_hover_enter_xy_speed_m_s") {
            double speed = 0.0;
            if (!parse_finite_double(value, speed) || speed <= 0.0) {
                throw std::invalid_argument("flight_control.smooth_hover_enter_xy_speed_m_s 必须为有限正数");
            }
            out.fc_smooth_hover_enter_xy_speed_m_s = speed;
        } else if (key == "fc_smooth_hover_enter_z_speed_m_s") {
            double speed = 0.0;
            if (!parse_finite_double(value, speed) || speed <= 0.0) {
                throw std::invalid_argument("flight_control.smooth_hover_enter_z_speed_m_s 必须为有限正数");
            }
            out.fc_smooth_hover_enter_z_speed_m_s = speed;
        } else if (key == "fc_smooth_hover_enter_tilt_deg") {
            double tilt = 0.0;
            if (!parse_finite_double(value, tilt) || tilt <= 0.0 || tilt >= 90.0) {
                throw std::invalid_argument("flight_control.smooth_hover_enter_tilt_deg 必须为 (0, 90) 之间的有限数值");
            }
            out.fc_smooth_hover_enter_tilt_deg = tilt;
        } else if (key == "fc_smooth_hover_exit_xy_speed_m_s") {
            double speed = 0.0;
            if (!parse_finite_double(value, speed) || speed <= 0.0) {
                throw std::invalid_argument("flight_control.smooth_hover_exit_xy_speed_m_s 必须为有限正数");
            }
            out.fc_smooth_hover_exit_xy_speed_m_s = speed;
        } else if (key == "fc_smooth_hover_exit_z_speed_m_s") {
            double speed = 0.0;
            if (!parse_finite_double(value, speed) || speed <= 0.0) {
                throw std::invalid_argument("flight_control.smooth_hover_exit_z_speed_m_s 必须为有限正数");
            }
            out.fc_smooth_hover_exit_z_speed_m_s = speed;
        } else if (key == "fc_smooth_hover_exit_tilt_deg") {
            double tilt = 0.0;
            if (!parse_finite_double(value, tilt) || tilt <= 0.0 || tilt >= 90.0) {
                throw std::invalid_argument("flight_control.smooth_hover_exit_tilt_deg 必须为 (0, 90) 之间的有限数值");
            }
            out.fc_smooth_hover_exit_tilt_deg = tilt;
        } else if (key == "fc_smooth_hover_settle_ms") {
            int settle_ms = 0;
            if (!parse_non_negative_int(value, settle_ms)) {
                throw std::invalid_argument("flight_control.smooth_hover_settle_ms 必须为非负整数");
            }
            out.fc_smooth_hover_settle_ms = settle_ms;
        } else if (key == "fc_smooth_hover_decel_xy_m_s2") {
            double decel = 0.0;
            if (!parse_finite_double(value, decel) || decel <= 0.0) {
                throw std::invalid_argument("flight_control.smooth_hover_decel_xy_m_s2 必须为有限正数");
            }
            out.fc_smooth_hover_decel_xy_m_s2 = decel;
        } else if (key == "fc_smooth_hover_decel_descent_m_s2") {
            double decel = 0.0;
            if (!parse_finite_double(value, decel) || decel <= 0.0) {
                throw std::invalid_argument("flight_control.smooth_hover_decel_descent_m_s2 必须为有限正数");
            }
            out.fc_smooth_hover_decel_descent_m_s2 = decel;
        } else if (key == "fc_smooth_hover_decel_climb_m_s2") {
            double decel = 0.0;
            if (!parse_finite_double(value, decel) || decel <= 0.0) {
                throw std::invalid_argument("flight_control.smooth_hover_decel_climb_m_s2 必须为有限正数");
            }
            out.fc_smooth_hover_decel_climb_m_s2 = decel;
        } else if (key == "fc_smooth_hover_max_duration_ms") {
            const int duration_ms = parse_positive_int(value);
            if (duration_ms == 0) {
                throw std::invalid_argument("flight_control.smooth_hover_max_duration_ms 必须为正整数");
            }
            out.fc_smooth_hover_max_duration_ms = duration_ms;
        } else if (key == "fc_rc_smooth_takeover_enabled") {
            if (value == "true") {
                out.fc_rc_smooth_takeover_enabled = true;
            } else if (value == "false") {
                out.fc_rc_smooth_takeover_enabled = false;
            } else {
                throw std::invalid_argument("flight_control.rc_smooth_takeover_enabled 必须为 true 或 false");
            }
        } else if (key == "fc_rc_smooth_takeover_channel") {
            const int channel = parse_positive_int(value);
            if (channel < 1 || channel > 18) {
                throw std::invalid_argument("flight_control.rc_smooth_takeover_channel 必须为 1 到 18 的整数");
            }
            out.fc_rc_smooth_takeover_channel = channel;
        } else if (key == "fc_rc_smooth_takeover_high_us") {
            const int high_us = parse_positive_int(value);
            if (high_us < 800 || high_us > 2200) {
                throw std::invalid_argument("flight_control.rc_smooth_takeover_high_us 必须为 800 到 2200 之间的整数");
            }
            out.fc_rc_smooth_takeover_high_us = high_us;
        } else if (key == "fc_rc_smooth_takeover_low_us") {
            const int low_us = parse_positive_int(value);
            if (low_us < 800 || low_us > 2200) {
                throw std::invalid_argument("flight_control.rc_smooth_takeover_low_us 必须为 800 到 2200 之间的整数");
            }
            out.fc_rc_smooth_takeover_low_us = low_us;
        } else if (key == "fc_rc_smooth_takeover_debounce_ms") {
            int debounce_ms = 0;
            if (!parse_non_negative_int(value, debounce_ms)) {
                throw std::invalid_argument("flight_control.rc_smooth_takeover_debounce_ms 必须为非负整数");
            }
            out.fc_rc_smooth_takeover_debounce_ms = debounce_ms;
        } else if (key == "fc_gps_time_sync_enabled") {
            if (value == "true") {
                out.fc_gps_time_sync_enabled = true;
            } else if (value == "false") {
                out.fc_gps_time_sync_enabled = false;
            } else {
                throw std::invalid_argument("flight_control.gps_time_sync_enabled 必须为 true 或 false");
            }
        } else if (key == "fc_gps_time_sync_sock_path") {
            if (value.empty() || value.front() != '/' || value.size() >= sizeof(sockaddr_un::sun_path)) {
                throw std::invalid_argument(
                    "flight_control.gps_time_sync_sock_path 必须为非空绝对路径且长度小于 108 字节");
            }
            out.fc_gps_time_sync_sock_path = value;
        } else if (key == "fc_gps_time_sync_rate_hz") {
            const int rate_hz = parse_positive_int(value);
            if (rate_hz < 1 || rate_hz > 10) {
                throw std::invalid_argument("flight_control.gps_time_sync_rate_hz 必须为 1 到 10 的整数");
            }
            out.fc_gps_time_sync_rate_hz = rate_hz;
        } else if (key == "bt_update_rate_hz") {
            const int rate_hz = parse_positive_int(value);
            if (rate_hz == 0) {
                throw std::invalid_argument("behavior_tree.tree_update_rate_hz 必须为正整数");
            }
            out.bt_update_rate_hz = rate_hz;
        } else if (key == "bt_node_timeout_ms") {
            const int timeout_ms = parse_positive_int(value);
            if (timeout_ms == 0) {
                throw std::invalid_argument("behavior_tree.node_timeout_ms 必须为正整数");
            }
            out.bt_node_timeout_ms = timeout_ms;
        } else if (key == "bt_mission_start_timeout_ms") {
            const int timeout_ms = parse_positive_int(value);
            if (timeout_ms == 0) {
                throw std::invalid_argument("behavior_tree.mission_start_timeout_ms 必须为正整数");
            }
            out.bt_mission_start_timeout_ms = timeout_ms;
        } else if (key == "bt_height_adjust_tolerance_m") {
            double tolerance = 0.0;
            if (!parse_finite_double(value, tolerance) || tolerance <= 0.0) {
                throw std::invalid_argument("behavior_tree.height_adjust_tolerance_m 必须为有限正数");
            }
            out.bt_height_adjust_tolerance_m = tolerance;
        } else if (key == "alert_voltage_threshold_v") {
            double threshold = 0.0;
            if (!parse_finite_double(value, threshold) || threshold < 0.0) {
                throw std::invalid_argument("safety.alert_voltage_threshold_v 必须为非负有限数");
            }
            out.alert_voltage_threshold_v = threshold;
        } else if (key == "geofence_enabled") {
            if (value == "true") {
                out.geofence_enabled = true;
            } else if (value == "false") {
                out.geofence_enabled = false;
            } else {
                throw std::invalid_argument("geofence.enabled 必须为 true 或 false");
            }
        } else if (key == "geofence_max_height_m") {
            double max_height_m = 0.0;
            if (!parse_finite_double(value, max_height_m) || max_height_m <= 0.0) {
                throw std::invalid_argument("geofence.max_height_m 必须为有限正数");
            }
            out.geofence_max_height_m = max_height_m;
        } else if (key == "anti_uav_guidance_mode") {
            if (value == "midcourse_px4_terminal") {
                out.anti_uav_guidance_mode = AntiUavGuidanceMode::MidcoursePx4Terminal;
            } else if (value == "midcourse_e2e") {
                out.anti_uav_guidance_mode = AntiUavGuidanceMode::MidcourseE2e;
            } else if (value == "midcourse_onboard_terminal") {
                out.anti_uav_guidance_mode = AntiUavGuidanceMode::MidcourseOnboardTerminal;
            } else if (value == "e2e") {
                out.anti_uav_guidance_mode = AntiUavGuidanceMode::E2e;
            } else {
                throw std::invalid_argument(
                    "anti-uav.guidance_mode 必须为 midcourse_px4_terminal、midcourse_e2e、midcourse_onboard_terminal 或 e2e");
            }
        } else if (key == "midcourse_init_timeout_ms") {
            const int timeout_ms = parse_positive_int(value);
            if (timeout_ms == 0) {
                throw std::invalid_argument("midcourse.init_timeout_ms 必须为正整数");
            }
            out.midcourse_init_timeout_ms = timeout_ms;
        } else if (key == "midcourse_target_history_size") {
            const int history_size = parse_positive_int(value);
            if (history_size < kMinMidcourseTargetHistorySize || history_size > kMaxMidcourseTargetHistorySize) {
                throw std::invalid_argument("midcourse.target_history_size 必须为 5 到 30 的整数");
            }
            out.midcourse_target_history_size = history_size;
        } else if (key == "midcourse_target_timeout_ms") {
            const int timeout_ms = parse_positive_int(value);
            if (timeout_ms == 0) {
                throw std::invalid_argument("midcourse.target_timeout_ms 必须为正整数");
            }
            out.midcourse_target_timeout_ms = timeout_ms;
        } else if (key == "midcourse_handover_signal") {
            if (value == "handover_ready") {
                out.midcourse_handover_signal = MidcourseHandoverSignal::HandoverReady;
            } else if (value == "following") {
                out.midcourse_handover_signal = MidcourseHandoverSignal::Following;
            } else {
                throw std::invalid_argument("midcourse.handover_signal 必须为 handover_ready 或 following");
            }
        } else if (key == "midcourse_reattack_following_on_failure") {
            if (value == "true") {
                out.midcourse_reattack_following_on_failure = true;
            } else if (value == "false") {
                out.midcourse_reattack_following_on_failure = false;
            } else {
                throw std::invalid_argument("midcourse.reattack_following_on_failure 必须为 true 或 false");
            }
        } else if (key == "midcourse_enter_on_handover") {
            if (value == "true") {
                out.midcourse_enter_on_handover = true;
            } else if (value == "false") {
                out.midcourse_enter_on_handover = false;
            } else {
                throw std::invalid_argument("midcourse.enter_on_handover 必须为 true 或 false");
            }
        } else if (key == "midcourse_config_file") {
            if (midcourse_config_configured) {
                throw std::invalid_argument("midcourse.algorithm_config_file 重复");
            }
            if (value.empty()) {
                throw std::invalid_argument("midcourse.algorithm_config_file 不能为空");
            }
            require_ini_section(value, "midcourse_algorithm", "中制导算法参数文件");
            out.midcourse_config_file = value;
            midcourse_config_configured = true;
        } else if (key == "px4_terminal_status_validity_ms") {
            out.px4_terminal_status_validity_ms = parse_positive_int(value);
            if (out.px4_terminal_status_validity_ms == 0) {
                throw std::invalid_argument("px4_terminal.status_validity_ms 必须为正整数");
            }
        } else if (key == "px4_terminal_start_timeout_ms") {
            out.px4_terminal_start_timeout_ms = parse_positive_int(value);
            if (out.px4_terminal_start_timeout_ms == 0) {
                throw std::invalid_argument("px4_terminal.start_timeout_ms 必须为正整数");
            }
        } else if (key == "px4_terminal_status_timeout_ms") {
            out.px4_terminal_status_timeout_ms = parse_positive_int(value);
            if (out.px4_terminal_status_timeout_ms == 0) {
                throw std::invalid_argument("px4_terminal.status_timeout_ms 必须为正整数");
            }
        } else if (key == "px4_terminal_stop_timeout_ms") {
            out.px4_terminal_stop_timeout_ms = parse_positive_int(value);
            if (out.px4_terminal_stop_timeout_ms == 0) {
                throw std::invalid_argument("px4_terminal.stop_timeout_ms 必须为正整数");
            }
        } else if (key == "e2e_config_file") {
            if (e2e_config_configured) {
                throw std::invalid_argument("e2e.config_file 重复");
            }
            if (value.empty()) {
                throw std::invalid_argument("e2e.config_file 不能为空");
            }
            out.e2e_config_file = value;
            e2e_config_configured = true;
        } else if (key == "e2e_auto_track_distance_m") {
            double distance_m = 0.0;
            if (!parse_finite_double(value, distance_m) || distance_m <= 0.0) {
                throw std::invalid_argument("e2e.auto_track_distance_m 必须为有限正数");
            }
            out.e2e_auto_track_distance_m = distance_m;
        } else if (key == "e2e_timeout_ms") {
            const int timeout_ms = parse_positive_int(value);
            if (timeout_ms == 0) {
                throw std::invalid_argument("e2e.timeout_ms 必须为正整数");
            }
            out.e2e_timeout_ms = timeout_ms;
        } else if (key == "e2e_terminal_timeout_ms") {
            const int timeout_ms = parse_positive_int(value);
            if (timeout_ms == 0) {
                throw std::invalid_argument("e2e.terminal_timeout_ms 必须为正整数");
            }
            out.e2e_terminal_timeout_ms = timeout_ms;
        } else if (key == "e2e_optical_loss_timeout_ms") {
            const int timeout_ms = parse_positive_int(value);
            if (timeout_ms == 0) {
                throw std::invalid_argument("e2e.optical_loss_timeout_ms 必须为正整数");
            }
            out.e2e_optical_loss_timeout_ms = timeout_ms;
        } else if (key == "e2e_warmup_duration_ms") {
            const int warmup_ms = parse_positive_int(value);
            if (warmup_ms == 0) {
                throw std::invalid_argument("e2e.warmup_duration_ms 必须为正整数");
            }
            out.e2e_warmup_duration_ms = warmup_ms;
        } else if (key == "e2e_v_max_m_s") {
            double v_max = 0.0;
            if (!parse_finite_double(value, v_max) || v_max < kMinE2eVMaxMS || v_max > kMaxE2eVMaxMS) {
                throw std::invalid_argument("e2e.v_max_m_s 必须为 18.0 到 65.0 之间的有限数值");
            }
            out.e2e_v_max_m_s = v_max;
        } else if (key == "e2e_gaze_assist_enable") {
            if (value == "true") {
                out.e2e_gaze_assist_enable = true;
            } else if (value == "false") {
                out.e2e_gaze_assist_enable = false;
            } else {
                throw std::invalid_argument("e2e.gaze_assist_enable 必须为 true 或 false");
            }
        } else if (key == "e2e_caged_pitch_deg") {
            double pitch_deg = 0.0;
            if (!parse_finite_double(value, pitch_deg) || pitch_deg < -90.0 || pitch_deg > 90.0) {
                throw std::invalid_argument("e2e.caged_pitch_deg 必须为 -90.0 到 90.0 之间的有限数值");
            }
            out.e2e_caged_pitch_deg = pitch_deg;
        } else if (key == "onboard_terminal_config_dir") {
            if (onboard_terminal_dir_configured) {
                throw std::invalid_argument("onboard_terminal.config_dir 重复");
            }
            if (value.empty()) {
                throw std::invalid_argument("onboard_terminal.config_dir 不能为空");
            }
            out.onboard_terminal_config_dir = value;
            onboard_terminal_dir_configured = true;
        } else if (key == "onboard_terminal_control_rate_hz") {
            const int rate_hz = parse_positive_int(value);
            if (rate_hz == 0 || rate_hz > kMaxOnboardTerminalControlRateHz) {
                throw std::invalid_argument("onboard_terminal.control_rate_hz 必须为 1 到 500 之间的正整数");
            }
            out.onboard_terminal_control_rate_hz = rate_hz;
        } else if (key == "onboard_terminal_timeout_ms") {
            const int timeout_ms = parse_positive_int(value);
            if (timeout_ms == 0) {
                throw std::invalid_argument("onboard_terminal.timeout_ms 必须为正整数");
            }
            out.onboard_terminal_timeout_ms = timeout_ms;
        } else {
            throw std::invalid_argument("未知配置项: " + section + "." + raw_key);
        }
    }
    if (file.bad()) {
        throw std::runtime_error("读取文件失败");
    }
    if (!profile_configured || profile.empty()) {
        throw std::runtime_error("deployment.profile 必须配置且不能为空");
    }
    for (const auto& [value, key] : {std::pair{out.pod_state_report_hz, "camera.pod_state_report_hz"},
                                     std::pair{out.bt_update_rate_hz, "behavior_tree.tree_update_rate_hz"},
                                     std::pair{out.midcourse_target_history_size, "midcourse.target_history_size"},
                                     std::pair{out.midcourse_target_timeout_ms, "midcourse.target_timeout_ms"}}) {
        if (value == 0) {
            throw std::invalid_argument(std::string("缺少必填配置项 ") + key);
        }
    }
    if (out.fc_smooth_hover_exit_xy_speed_m_s >= out.fc_smooth_hover_enter_xy_speed_m_s) {
        throw std::invalid_argument(
            "flight_control.smooth_hover_exit_xy_speed_m_s 必须小于 smooth_hover_enter_xy_speed_m_s");
    }
    if (out.fc_smooth_hover_exit_z_speed_m_s >= out.fc_smooth_hover_enter_z_speed_m_s) {
        throw std::invalid_argument(
            "flight_control.smooth_hover_exit_z_speed_m_s 必须小于 smooth_hover_enter_z_speed_m_s");
    }
    if (out.fc_smooth_hover_exit_tilt_deg >= out.fc_smooth_hover_enter_tilt_deg) {
        throw std::invalid_argument(
            "flight_control.smooth_hover_exit_tilt_deg 必须小于 smooth_hover_enter_tilt_deg");
    }
    if (out.fc_rc_smooth_takeover_low_us >= out.fc_rc_smooth_takeover_high_us) {
        throw std::invalid_argument(
            "flight_control.rc_smooth_takeover_low_us 必须小于 rc_smooth_takeover_high_us");
    }
    if (anti_uav_uses_e2e(out.anti_uav_guidance_mode)) {
        if (out.e2e_config_file.empty()) {
            throw std::invalid_argument("e2e.config_file 不能为空");
        }
        require_ini_section(out.e2e_config_file, "e2e", "E2E 算法配置文件");
    }
    return profile;
}

}  // namespace

bool load_config(const std::string& path, AppConfig& out, const std::vector<std::string>* local_ipv4_addresses) {
    AppConfig loaded;
    std::string profile;
    bool onboard_terminal_dir_configured = false;
    try {
        profile = read_main_config(path, loaded, onboard_terminal_dir_configured);
        if (local_ipv4_addresses == nullptr) {
            apply_profile(profile, get_local_ipv4_addresses(), loaded);
        } else {
            apply_profile(profile, *local_ipv4_addresses, loaded);
        }
        const auto seeker_type = seeker_type_for_pod_model(loaded.pod_model);
        if (seeker_type == plane::common::SeekerType::TwoAxisGimbal) {
            if (loaded.seeker_config_dir.empty()) {
                throw std::runtime_error("缺少必填配置项 deployment.seeker_config_dir");
            }
            loaded.seeker_config_file =
                (std::filesystem::path(loaded.seeker_config_dir) / (loaded.pod_model + ".ini"))
                    .lexically_normal()
                    .string();
            require_ini_section(loaded.seeker_config_file, "seeker", "导引头参数文件");
        }
        if (seeker_type == plane::common::SeekerType::Strapdown ||
            seeker_type == plane::common::SeekerType::TwoAxisGimbal) {
            const char* ini_name = seeker_type == plane::common::SeekerType::Strapdown
                                       ? "terminal_strapdown.ini"
                                       : "terminal_two_axis_gimbal.ini";
            loaded.onboard_terminal_config_file =
                (std::filesystem::path(loaded.onboard_terminal_config_dir) / ini_name).lexically_normal().string();
            if (anti_uav_uses_onboard_terminal(loaded.anti_uav_guidance_mode) || onboard_terminal_dir_configured) {
                require_ini_section(loaded.onboard_terminal_config_file, "terminal_algorithm",
                                    "机载末制导算法参数文件");
            }
        } else if (anti_uav_uses_onboard_terminal(loaded.anti_uav_guidance_mode)) {
            throw std::runtime_error("启用 midcourse_onboard_terminal 模式需要受支持的 pod_model，当前 pod_model=" +
                                     (loaded.pod_model.empty() ? std::string("<空>") : loaded.pod_model));
        }
    } catch (const std::exception& error) {
        SPDLOG_ERROR("加载配置失败: path={} {}", profile.empty() ? path : profile, error.what());
        return false;
    }
    loaded.is_sim = detect_is_simulation(loaded);
    out = std::move(loaded);
    return true;
}

bool load_log_level(const std::string& path, spdlog::level::level_enum& out, std::string& error) {
    std::ifstream file(path);
    if (!file.is_open()) {
        error = "无法打开文件";
        return false;
    }

    auto loaded = spdlog::level::info;
    bool configured = false;
    std::string section;
    std::string line;
    int line_number = 0;
    while (std::getline(file, line)) {
        ++line_number;
        line = trim(line);
        if (line.empty() || line.front() == '#' || line.front() == ';') {
            continue;
        }
        if (line.front() == '[') {
            section = section_name(line);
            if (section.empty()) {
                error = "无法解析配置节，行号=" + std::to_string(line_number);
                return false;
            }
            continue;
        }
        const auto separator = line.find('=');
        if (separator == std::string::npos || section.empty()) {
            error = "无法解析配置项，行号=" + std::to_string(line_number);
            return false;
        }
        if (section != "logging" || trim(line.substr(0, separator)) != "level") {
            continue;
        }
        if (configured) {
            error = "logging.level 重复";
            return false;
        }
        const std::string value = trim(line.substr(separator + 1));
        if (!parse_log_level(value, loaded)) {
            error = "logging.level 非法: " + value;
            return false;
        }
        configured = true;
    }
    if (file.bad()) {
        error = "读取文件失败";
        return false;
    }
    out = loaded;
    error.clear();
    return true;
}

}  // namespace plane::core

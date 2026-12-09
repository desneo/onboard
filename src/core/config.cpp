#include "core/config.h"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <map>
#include <memory>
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

TwoAxisGimbalDegreesConfig load_gimbal_config(const std::string& path, const std::string& pod_model) {
    std::unordered_map<std::string, IniOptions> sections;
    try {
        sections = read_profile(path);
    } catch (const std::exception& error) {
        throw std::runtime_error("读取导引头参数文件失败: path=" + path + " " + error.what());
    }
    const auto selected = sections.find(pod_model);
    if (selected == sections.end()) {
        throw std::runtime_error("导引头参数缺少型号章节: path=" + path + " pod_model=" + pod_model);
    }
    static constexpr std::array fields{
        std::pair{"mount_yaw_deg", &TwoAxisGimbalDegreesConfig::mount_yaw_deg},
        std::pair{"mount_pitch_deg", &TwoAxisGimbalDegreesConfig::mount_pitch_deg},
        std::pair{"az_min_deg", &TwoAxisGimbalDegreesConfig::az_min_deg},
        std::pair{"az_max_deg", &TwoAxisGimbalDegreesConfig::az_max_deg},
        std::pair{"el_min_deg", &TwoAxisGimbalDegreesConfig::el_min_deg},
        std::pair{"el_max_deg", &TwoAxisGimbalDegreesConfig::el_max_deg},
        std::pair{"az_rate_max_deg_s", &TwoAxisGimbalDegreesConfig::az_rate_max_deg_s},
        std::pair{"el_rate_max_deg_s", &TwoAxisGimbalDegreesConfig::el_rate_max_deg_s},
        std::pair{"state_timeout_s", &TwoAxisGimbalDegreesConfig::state_timeout_s},
    };
    if (selected->second.size() != fields.size()) {
        throw std::runtime_error("导引头参数项数量不正确: pod_model=" + pod_model);
    }
    TwoAxisGimbalDegreesConfig config{};
    for (const auto& [key, member] : fields) {
        const auto value = selected->second.find(key);
        if (value == selected->second.end()) {
            throw std::runtime_error("导引头参数缺少配置项: pod_model=" + pod_model + " key=" + key);
        }
        std::size_t parsed = 0;
        double number = 0.0;
        try {
            number = std::stod(value->second, &parsed);
        } catch (const std::exception&) {
            throw std::runtime_error("导引头参数值非法: pod_model=" + pod_model + " key=" + key);
        }
        if (parsed != value->second.size() || !std::isfinite(number)) {
            throw std::runtime_error("导引头参数值非法: pod_model=" + pod_model + " key=" + key);
        }
        config.*member = number;
    }
    if (config.az_min_deg >= config.az_max_deg || config.el_min_deg >= config.el_max_deg ||
        config.az_rate_max_deg_s <= 0.0 || config.el_rate_max_deg_s <= 0.0 || config.state_timeout_s <= 0.0) {
        throw std::runtime_error("导引头参数范围非法: pod_model=" + pod_model);
    }
    return config;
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

void apply_profile(const std::string& path, const std::vector<std::string>& local_addresses, AppConfig& config) {
    auto entries = read_profile(path);
    const auto groundstation = entries.extract("groundstation");
    const auto groundstation_ip = groundstation.empty() ? std::string{} : profile_value(groundstation.mapped(), "ip");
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
    if (!groundstation_ip.empty()) {
        in_addr address{};
        const bool valid_ip = inet_pton(AF_INET, groundstation_ip.c_str(), &address) == 1;
        const auto ipv4 = ntohl(address.s_addr);
        const auto first_octet = ipv4 >> 24;
        if (!valid_ip || first_octet == 0 || first_octet == 127 || first_octet >= 224) {
            throw std::runtime_error("groundstation.ip 须为有效的单播 IPv4: " + groundstation_ip);
        }
        if (board_ips.count(ipv4) != 0) {
            throw std::runtime_error("groundstation.ip 与 board_ip 重复: " + groundstation_ip);
        }
        zenoh_connect = zenoh_tcp_endpoint(groundstation_ip);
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

bool load_midcourse_algorithm_option(const std::string& key, const std::string& value, AppConfig& out) {
    using plane::algorithm::MidCourseConfig;
    using plane::algorithm::MidcourseControlMode;
    static const std::unordered_map<std::string, double MidCourseConfig::*> numeric_fields = {
        {"max_horizontal_speed_m_s", &MidCourseConfig::max_horizontal_speed_m_s},
        {"max_climb_speed_m_s", &MidCourseConfig::max_climb_speed_m_s},
        {"max_descent_speed_m_s", &MidCourseConfig::max_descent_speed_m_s},
        {"cmd_accel_max_m_s2", &MidCourseConfig::cmd_accel_max_m_s2},
        {"vehicle_mass_kg", &MidCourseConfig::vehicle_mass_kg},
        {"max_thrust_n", &MidCourseConfig::max_thrust_n},
        {"update_dt_s", &MidCourseConfig::update_dt_s},
        {"target_invalid_grace_s", &MidCourseConfig::target_invalid_grace_s},
        {"hover_brake_accel_m_s2", &MidCourseConfig::hover_brake_accel_m_s2},
        {"yaw_rate_max_deg_s", &MidCourseConfig::yaw_rate_max_deg_s},
        {"half_fov_deg", &MidCourseConfig::half_fov_deg},
        {"r_capture_min_m", &MidCourseConfig::r_capture_min_m},
        {"r_capture_max_m", &MidCourseConfig::r_capture_max_m},
        {"r_capture_nominal_m", &MidCourseConfig::r_capture_nominal_m},
        {"capture_discount", &MidCourseConfig::capture_discount},
        {"sigma_dot_max_deg_s", &MidCourseConfig::sigma_dot_max_deg_s},
        {"speed_ratio", &MidCourseConfig::speed_ratio},
        {"tol_pos_m", &MidCourseConfig::tol_pos_m},
        {"tol_vel_m", &MidCourseConfig::tol_vel_m},
        {"tol_accel_m_s2", &MidCourseConfig::tol_accel_m_s2},
        {"min_altitude_m", &MidCourseConfig::min_altitude_m},
        {"w_time", &MidCourseConfig::w_time},
        {"w_speed", &MidCourseConfig::w_speed},
        {"w_accel", &MidCourseConfig::w_accel},
        {"handover_terminal_weight", &MidCourseConfig::handover_terminal_weight},
        {"replan_period_s", &MidCourseConfig::replan_period_s},
        {"replan_freeze_s", &MidCourseConfig::replan_freeze_s},
        {"short_prediction_max_s", &MidCourseConfig::short_prediction_max_s},
        {"mode_hysteresis", &MidCourseConfig::mode_hysteresis},
        {"mode_dwell_s", &MidCourseConfig::mode_dwell_s},
        {"anchor_smooth_max_m", &MidCourseConfig::anchor_smooth_max_m},
        {"anchor_smooth_speed_k", &MidCourseConfig::anchor_smooth_speed_k},
        {"track_gain_k", &MidCourseConfig::track_gain_k},
        {"track_gain_d", &MidCourseConfig::track_gain_d},
        {"track_max_corr", &MidCourseConfig::track_max_corr},
        {"recovery_gain_k", &MidCourseConfig::recovery_gain_k},
        {"recovery_margin_m", &MidCourseConfig::recovery_margin_m},
        {"recovery_exit_hold_s", &MidCourseConfig::recovery_exit_hold_s},
        {"recovery_vz_deadband_m_s", &MidCourseConfig::recovery_vz_deadband_m_s},
        {"recovery_altitude_tolerance_m", &MidCourseConfig::recovery_altitude_tolerance_m},
        {"follow_gain_k", &MidCourseConfig::follow_gain_k},
        {"follow_ref_natural_freq", &MidCourseConfig::follow_ref_natural_freq},
        {"follow_ref_damping_ratio", &MidCourseConfig::follow_ref_damping_ratio},
        {"follow_ref_max_accel_m_s2", &MidCourseConfig::follow_ref_max_accel_m_s2},
        {"follow_ref_max_speed_m_s", &MidCourseConfig::follow_ref_max_speed_m_s},
        {"confirm_boresight_deg", &MidCourseConfig::confirm_boresight_deg},
        {"confirm_rate_deg_s", &MidCourseConfig::confirm_rate_deg_s},
        {"confirm_hold_s", &MidCourseConfig::confirm_hold_s},
        {"handover_ready_hold_s", &MidCourseConfig::handover_ready_hold_s},
        {"handover_ready_exit_scale", &MidCourseConfig::handover_ready_exit_scale},
    };
    const auto field = numeric_fields.find(key);
    try {
        if (field != numeric_fields.end()) {
            std::size_t parsed = 0;
            const double number = std::stod(value, &parsed);
            if (parsed == value.size() && std::isfinite(number)) {
                if ((key == "replan_period_s" || key == "replan_freeze_s") && number <= 0.0) {
                    throw std::invalid_argument("重规划周期和冻结时长必须为正数");
                }
                if (key == "short_prediction_max_s" && number < 0.0) {
                    throw std::invalid_argument("short_prediction_max_s 必须为有限非负数");
                }
                if ((key == "follow_ref_natural_freq" || key == "follow_ref_damping_ratio" ||
                     key == "follow_ref_max_accel_m_s2") &&
                    number <= 0.0) {
                    throw std::invalid_argument(key + " 必须为有限正数");
                }
                if (key == "follow_ref_max_speed_m_s" && number < 0.0) {
                    throw std::invalid_argument("follow_ref_max_speed_m_s 必须为有限非负数");
                }
                out.midcourse_algorithm.*(field->second) = number;
                return true;
            }
        } else if (key == "platform_direction_count") {
            std::size_t parsed = 0;
            const int count = std::stoi(value, &parsed);
            if (parsed == value.size() && count >= 0 && count <= 32) {
                out.midcourse_algorithm.platform_direction_count = count;
                return true;
            }
        } else if (key == "control_output_mode") {
            if (value == "VelocityAcceleration") {
                out.midcourse_algorithm.control_output_mode = MidcourseControlMode::VelocityAcceleration;
                return true;
            }
            if (value == "Velocity") {
                out.midcourse_algorithm.control_output_mode = MidcourseControlMode::Velocity;
                return true;
            }
            if (value == "Attitude") {
                out.midcourse_algorithm.control_output_mode = MidcourseControlMode::Attitude;
                return true;
            }
        } else if (key == "yaw_mode") {
            if (value == "0" || value == "1") {
                out.midcourse_algorithm.yaw_mode = value == "1" ? 1 : 0;
                return true;
            }
        } else if (key == "use_px4_limits" || key == "use_cost_search" ||
                   key == "enable_internal_terminal_confirmation") {
            if (value == "true" || value == "false") {
                if (key == "use_px4_limits") {
                    out.midcourse_use_px4_limits = value == "true";
                } else if (key == "use_cost_search") {
                    out.midcourse_algorithm.use_cost_search = value == "true";
                } else {
                    out.midcourse_algorithm.enable_internal_terminal_confirmation = value == "true";
                }
                return true;
            }
        } else {
            return false;
        }
    } catch (const std::invalid_argument&) {
    } catch (const std::out_of_range&) {
    }
    throw std::invalid_argument("中制导算法配置值非法: " + key + "=" + value);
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
        {"flight_control.route_speed_m_s", "fc_route_speed_m_s"},
        {"flight_control.attitude_rate_hz", "fc_attitude_rate_hz"},
        {"flight_control.pos_vel_rate_hz", "fc_pos_vel_rate_hz"},
        {"behavior_tree.tree_update_rate_hz", "bt_update_rate_hz"},
        {"behavior_tree.node_timeout_ms", "bt_node_timeout_ms"},
        {"behavior_tree.mission_start_timeout_ms", "bt_mission_start_timeout_ms"},
        {"behavior_tree.height_adjust_tolerance_m", "bt_height_adjust_tolerance_m"},
        {"safety.alert_voltage_threshold_v", "alert_voltage_threshold_v"},
        {"midcourse.init_timeout_ms", "midcourse_init_timeout_ms"},
        {"midcourse.target_history_size", "midcourse_target_history_size"},
        {"midcourse.target_timeout_ms", "midcourse_target_timeout_ms"},
        {"midcourse.handover_signal", "midcourse_handover_signal"},
        {"midcourse.target_invalid_grace_s", "midcourse_target_invalid_grace_s"},
        {"terminal_guidance.enter_on_handover", "terminal_guidance_enter_on_handover"},
        {"terminal_guidance.status_validity_ms", "terminal_guidance_status_validity_ms"},
        {"terminal_guidance.start_timeout_ms", "terminal_guidance_start_timeout_ms"},
        {"terminal_guidance.status_timeout_ms", "terminal_guidance_status_timeout_ms"},
        {"terminal_guidance.stop_timeout_ms", "terminal_guidance_stop_timeout_ms"},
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

std::string read_main_config(const std::string& path, AppConfig& out) {
    std::ifstream file(path);
    if (!file.is_open()) {
        throw std::runtime_error("无法打开文件");
    }

    std::string profile;
    bool profile_configured = false;
    bool midcourse_update_dt_configured = false;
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
        if (section == "deployment" && raw_key == "gimbal_config_file") {
            out.gimbal_config_file = value;
            continue;
        }
        if (section == "midcourse_algorithm") {
            if (raw_key.rfind("gimbal.", 0) == 0) {
                throw std::invalid_argument("云台参数须配置在 deployment.gimbal_config_file 指向的型号章节");
            }
            if (!load_midcourse_algorithm_option(raw_key, value, out)) {
                SPDLOG_WARN("未知配置项: {}.{}", section, raw_key);
            } else if (raw_key == "update_dt_s") {
                midcourse_update_dt_configured = true;
            }
            continue;
        }
        const std::string key = canonical_key(section, raw_key);
        if (key == "safe_height_m") {
            out.system_param.safeHeight_m = std::stod(value);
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
            out.state_report_period_ms = std::stoi(value);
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
            out.comm_ack_timeout_ms = std::stoi(value);
        } else if (key == "comm_ack_max_retries") {
            out.comm_ack_max_retries = std::stoi(value);
        } else if (key == "comm_rx_queue_max") {
            out.comm_rx_queue_max = std::stoi(value);
        } else if (key == "fc_heartbeat_timeout_ms") {
            out.fc_heartbeat_timeout_ms = std::stoi(value);
        } else if (key == "fc_telemetry_rate_hz") {
            const int rate_hz = parse_positive_int(value);
            if (rate_hz == 0) {
                throw std::invalid_argument("flight_control.telemetry_rate_hz 必须为正整数");
            }
            out.fc_telemetry_rate_hz = rate_hz;
        } else if (key == "fc_route_speed_m_s") {
            out.fc_route_speed_m_s = std::stod(value);
        } else if (key == "fc_attitude_rate_hz") {
            out.fc_attitude_rate_hz = std::stod(value);
            if (!std::isfinite(out.fc_attitude_rate_hz) || out.fc_attitude_rate_hz <= 0.0) {
                throw std::invalid_argument("flight_control.attitude_rate_hz 必须为正数");
            }
        } else if (key == "fc_pos_vel_rate_hz") {
            out.fc_pos_vel_rate_hz = std::stod(value);
            if (!std::isfinite(out.fc_pos_vel_rate_hz) || out.fc_pos_vel_rate_hz <= 0.0) {
                throw std::invalid_argument("flight_control.pos_vel_rate_hz 必须为正数");
            }
        } else if (key == "bt_update_rate_hz") {
            const int rate_hz = parse_positive_int(value);
            if (rate_hz == 0) {
                throw std::invalid_argument("behavior_tree.tree_update_rate_hz 必须为正整数");
            }
            out.bt_update_rate_hz = rate_hz;
        } else if (key == "bt_node_timeout_ms") {
            out.bt_node_timeout_ms = std::stoi(value);
        } else if (key == "bt_mission_start_timeout_ms") {
            const int timeout_ms = parse_positive_int(value);
            if (timeout_ms == 0) {
                throw std::invalid_argument("behavior_tree.mission_start_timeout_ms 必须为正整数");
            }
            out.bt_mission_start_timeout_ms = timeout_ms;
        } else if (key == "bt_height_adjust_tolerance_m") {
            out.bt_height_adjust_tolerance_m = std::stod(value);
        } else if (key == "alert_voltage_threshold_v") {
            out.alert_voltage_threshold_v = std::stod(value);
        } else if (key == "midcourse_init_timeout_ms") {
            out.midcourse_init_timeout_ms = std::stoi(value);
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
        } else if (key == "midcourse_target_invalid_grace_s") {
            load_midcourse_algorithm_option(raw_key, value, out);
        } else if (key == "e2e.guidance_mode") {
            if (value != "midcourse" && value != "e2e" && value != "e2e_check") {
                throw std::invalid_argument("e2e.guidance_mode 非法: " + value);
            }
            out.e2e_guidance_mode = value;
        } else if (key == "e2e.config_json") {
            if (value.empty()) {
                throw std::invalid_argument("e2e.config_json 不能为空");
            }
            out.e2e_config_json = value;
        } else if (key == "e2e.control_hz") {
            out.e2e_control_hz = std::stod(value);
            if (!std::isfinite(out.e2e_control_hz) || out.e2e_control_hz <= 0.0) {
                throw std::invalid_argument("e2e.control_hz 必须为正数");
            }
        } else if (key == "e2e.warmup_s") {
            out.e2e_warmup_s = std::stod(value);
            if (!std::isfinite(out.e2e_warmup_s) || out.e2e_warmup_s < 0.0) {
                throw std::invalid_argument("e2e.warmup_s 不能为负数");
            }
        } else if (key == "e2e.v_max_m_s") {
            out.e2e_v_max_m_s = std::stod(value);
            if (!std::isfinite(out.e2e_v_max_m_s) || out.e2e_v_max_m_s < 18.0 || out.e2e_v_max_m_s > 65.0) {
                throw std::invalid_argument("e2e.v_max_m_s 超出有效范围 [18, 65]");
            }
        } else if (key == "e2e.auto_track_distance_m") {
            out.e2e_auto_track_distance_m = std::stod(value);
            if (!std::isfinite(out.e2e_auto_track_distance_m) || out.e2e_auto_track_distance_m < 0.0) {
                throw std::invalid_argument("e2e.auto_track_distance_m 不能为负数");
            }
        } else if (key == "e2e.timeout_ms") {
            std::size_t pos = 0;
            const long long parsed = std::stoll(value, &pos);
            if (pos != value.size() || parsed < 0) {
                throw std::invalid_argument("e2e.timeout_ms 必须为非负整数");
            }
            out.e2e_timeout_ms = static_cast<std::int64_t>(parsed);
        } else if (key == "e2e.gaze_assist_enable") {
            out.e2e_gaze_assist_enable = parse_bool(value);
        } else if (key == "e2e.caged_pitch_deg") {
            out.e2e_caged_pitch_deg = std::stod(value);
            if (!std::isfinite(out.e2e_caged_pitch_deg) || out.e2e_caged_pitch_deg < -90.0 ||
                out.e2e_caged_pitch_deg > 30.0) {
                throw std::invalid_argument("e2e.caged_pitch_deg 超出有效范围 [-90, 30]");
            }
        } else if (key == "e2e.log_dir") {
            out.e2e_log_dir = value;
        } else if (key == "terminal_guidance_enter_on_handover") {
            if (value == "true") {
                out.terminal_guidance_enter_on_handover = true;
            } else if (value == "false") {
                out.terminal_guidance_enter_on_handover = false;
            } else {
                throw std::invalid_argument("terminal_guidance.enter_on_handover 必须为 true 或 false");
            }
        } else if (key == "terminal_guidance_status_validity_ms") {
            out.terminal_guidance_status_validity_ms = parse_positive_int(value);
            if (out.terminal_guidance_status_validity_ms == 0) {
                throw std::invalid_argument("terminal_guidance.status_validity_ms 必须为正整数");
            }
        } else if (key == "terminal_guidance_start_timeout_ms") {
            out.terminal_guidance_start_timeout_ms = parse_positive_int(value);
            if (out.terminal_guidance_start_timeout_ms == 0) {
                throw std::invalid_argument("terminal_guidance.start_timeout_ms 必须为正整数");
            }
        } else if (key == "terminal_guidance_status_timeout_ms") {
            out.terminal_guidance_status_timeout_ms = parse_positive_int(value);
            if (out.terminal_guidance_status_timeout_ms == 0) {
                throw std::invalid_argument("terminal_guidance.status_timeout_ms 必须为正整数");
            }
        } else if (key == "terminal_guidance_stop_timeout_ms") {
            out.terminal_guidance_stop_timeout_ms = parse_positive_int(value);
            if (out.terminal_guidance_stop_timeout_ms == 0) {
                throw std::invalid_argument("terminal_guidance.stop_timeout_ms 必须为正整数");
            }
        } else {
            SPDLOG_WARN("未知配置项: {}.{}", section, raw_key);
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
    const double tick_period_s = out.bt_tick_period_s();
    if (midcourse_update_dt_configured) {
        if (out.midcourse_algorithm.update_dt_s <= 0.0 ||
            std::abs(out.midcourse_algorithm.update_dt_s - tick_period_s) > 1e-9) {
            throw std::invalid_argument(
                "midcourse_algorithm.update_dt_s 必须为正数并与 behavior_tree.tree_update_rate_hz 对应");
        }
    } else {
        out.midcourse_algorithm.update_dt_s = tick_period_s;
    }
    return profile;
}

}  // namespace

bool load_config(const std::string& path, AppConfig& out, const std::vector<std::string>* local_ipv4_addresses) {
    AppConfig loaded = out;
    loaded.log_flush_interval_ms = kDefaultLogFlushIntervalMs;
    loaded.log_level = spdlog::level::info;
    loaded.pod_state_report_hz = 0;
    loaded.gimbal_config_file.clear();
    loaded.gimbal_degrees.reset();
    loaded.bt_update_rate_hz = 0;
    loaded.bt_mission_start_timeout_ms = 3000;
    loaded.fc_telemetry_rate_hz = 30;
    loaded.fc_attitude_rate_hz = 200.0;
    loaded.fc_pos_vel_rate_hz = 60.0;
    loaded.midcourse_target_history_size = 0;
    loaded.midcourse_target_timeout_ms = 0;
    loaded.midcourse_handover_signal = MidcourseHandoverSignal::HandoverReady;
    loaded.terminal_guidance_enter_on_handover = true;
    loaded.e2e_guidance_mode = "midcourse";
    loaded.e2e_config_json = "config/e2e/config/gazebo_sim_aisheng_d75.json";
    loaded.e2e_control_hz = 60.0;
    loaded.e2e_warmup_s = 2.0;
    loaded.e2e_v_max_m_s = 40.0;
    loaded.e2e_auto_track_distance_m = 200.0;
    loaded.e2e_timeout_ms = 300000;
    loaded.e2e_gaze_assist_enable = true;
    loaded.e2e_caged_pitch_deg = -52.0;
    loaded.e2e_log_dir = "logs/e2e";
    std::string profile;
    try {
        profile = read_main_config(path, loaded);
        if (local_ipv4_addresses == nullptr) {
            apply_profile(profile, get_local_ipv4_addresses(), loaded);
        } else {
            apply_profile(profile, *local_ipv4_addresses, loaded);
        }
        if (const auto seeker_type = midcourse_seeker_type_for_pod_model(loaded.pod_model)) {
            loaded.midcourse_algorithm.seeker_type = *seeker_type;
            if (*seeker_type == plane::algorithm::MidcourseSeekerType::TwoAxisGimbal) {
                if (loaded.gimbal_config_file.empty()) {
                    throw std::runtime_error("缺少必填配置项 deployment.gimbal_config_file");
                }
                loaded.gimbal_degrees = load_gimbal_config(loaded.gimbal_config_file, loaded.pod_model);
            }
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

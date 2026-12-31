#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "core/log.h"
#include "device/seeker.h"
#include "model/message.h"

namespace plane::core {

inline constexpr int kMinMidcourseTargetHistorySize = 5;
inline constexpr int kMaxMidcourseTargetHistorySize = 30;
inline constexpr double kMinE2eVMaxMS = 18.0;
inline constexpr double kMaxE2eVMaxMS = 65.0;
inline constexpr int kMaxOnboardTerminalControlRateHz = 500;

/// 反无任务制导分支：中制导+PX4 飞控末制导、中制导+机载 E2E 末制导、中制导+机载传统末制导，或全程端到端（E2E）。
enum class AntiUavGuidanceMode {
    MidcoursePx4Terminal,
    MidcourseE2e,
    MidcourseOnboardTerminal,
    E2e,
};

inline constexpr std::string_view anti_uav_guidance_mode_name(AntiUavGuidanceMode mode) {
    switch (mode) {
        case AntiUavGuidanceMode::MidcoursePx4Terminal:
            return "midcourse_px4_terminal";
        case AntiUavGuidanceMode::MidcourseE2e:
            return "midcourse_e2e";
        case AntiUavGuidanceMode::MidcourseOnboardTerminal:
            return "midcourse_onboard_terminal";
        case AntiUavGuidanceMode::E2e:
            return "e2e";
    }
    return "midcourse_px4_terminal";
}

inline constexpr bool anti_uav_uses_e2e(AntiUavGuidanceMode mode) {
    return mode == AntiUavGuidanceMode::E2e || mode == AntiUavGuidanceMode::MidcourseE2e;
}

inline constexpr bool anti_uav_uses_onboard_terminal(AntiUavGuidanceMode mode) {
    return mode == AntiUavGuidanceMode::MidcourseOnboardTerminal;
}

inline constexpr bool anti_uav_uses_high_rate_attitude(AntiUavGuidanceMode mode) {
    return anti_uav_uses_e2e(mode) || anti_uav_uses_onboard_terminal(mode);
}

/// 中制导满足交班与自动锁定判断使用的算法输出信号。
enum class MidcourseHandoverSignal {
    HandoverReady,
    Following,
};

inline constexpr std::string_view midcourse_handover_signal_name(MidcourseHandoverSignal signal) {
    return signal == MidcourseHandoverSignal::Following ? "following" : "handover_ready";
}

/// 运行配置；第一版系统参数与 SystemParam 对齐（ARCHITECTURE §7）。
struct AppConfig {
    plane::common::SystemParam system_param;
    std::string log_dir = "logs";
    int log_flush_interval_ms = kDefaultLogFlushIntervalMs;
    spdlog::level::level_enum log_level = spdlog::level::info;
    int state_report_period_ms = 1000;

    std::string board_ip;
    std::string pod_local_ip;
    std::string pod_model;
    std::string seeker_config_dir;
    std::string seeker_config_file;
    std::string pod_video_url;
    std::string pod_control_url;
    bool pod_status_forward_enabled = false;
    std::string pod_status_forward_url;
    int pod_state_report_hz = 0;

    std::string plane_id;
    std::string zenoh_config_file;
    std::string zenoh_connect;
    std::string zenoh_listen;
    bool debug_zenoh_log = false;  ///< Zenoh 调试日志：打印每条消息发送的目标端点。
    int comm_ack_timeout_ms = 500;
    int comm_ack_max_retries = 3;
    int comm_rx_queue_max = 1024;

    std::string fc_link_type;
    std::string fc_udp_url;
    std::string fc_serial_device;
    int fc_serial_baud = 0;
    int fc_heartbeat_timeout_ms = 5000;
    int fc_telemetry_rate_hz = 30;       ///< 飞控核心运动遥测（位置、NED 速度、欧拉角姿态）基础请求频率（Hz）。
    int fc_high_rate_attitude_hz = 100;  ///< 高响应机载制导分支（e2e/midcourse_e2e/midcourse_onboard_terminal）的 ATTITUDE 请求频率（Hz）。
    double fc_route_speed_m_s = 5.0;
    double fc_smooth_hover_enter_xy_speed_m_s = 8.0;
    double fc_smooth_hover_enter_z_speed_m_s = 2.5;
    double fc_smooth_hover_enter_tilt_deg = 18.0;
    double fc_smooth_hover_exit_xy_speed_m_s = 5.0;
    double fc_smooth_hover_exit_z_speed_m_s = 1.0;
    double fc_smooth_hover_exit_tilt_deg = 12.0;
    int fc_smooth_hover_settle_ms = 100;
    double fc_smooth_hover_decel_xy_m_s2 = 5.5;
    double fc_smooth_hover_decel_descent_m_s2 = 4.0;
    double fc_smooth_hover_decel_climb_m_s2 = 2.0;
    int fc_smooth_hover_max_duration_ms = 10000;
    bool fc_rc_smooth_takeover_enabled = false;
    int fc_rc_smooth_takeover_channel = 7;
    int fc_rc_smooth_takeover_high_us = 1700;
    int fc_rc_smooth_takeover_low_us = 1300;
    int fc_rc_smooth_takeover_debounce_ms = 60;
    bool fc_gps_time_sync_enabled = true;
    std::string fc_gps_time_sync_sock_path = "/run/chrony/plane-gps.sock";
    int fc_gps_time_sync_rate_hz = 5;

    /// 是否仿真飞机：udp 链路且 fc_udp_url 端口处于当前 SITL 的 14580-14589，
    /// 或兼容的旧端口 14280-14289 时置为 true，同时用于 AgentInfo.isSim。
    bool is_sim = false;

    int bt_update_rate_hz = 0;
    int bt_node_timeout_ms = 600000;
    int bt_mission_start_timeout_ms = 3000;  ///< 下发 StartMission 后等待进入 Mission 模式的启动确认超时（毫秒）
    double bt_height_adjust_tolerance_m = 1.0;

    double bt_tick_period_s() const { return bt_update_rate_hz > 0 ? 1.0 / bt_update_rate_hz : 0.0; }

    double alert_voltage_threshold_v = 21.0;

    bool geofence_enabled = true;
    double geofence_max_height_m = 250.0;

    AntiUavGuidanceMode anti_uav_guidance_mode = AntiUavGuidanceMode::MidcoursePx4Terminal;

    int midcourse_init_timeout_ms = 30000;
    int midcourse_target_history_size = 0;
    int midcourse_target_timeout_ms = 0;
    MidcourseHandoverSignal midcourse_handover_signal = MidcourseHandoverSignal::HandoverReady;
    bool midcourse_reattack_following_on_failure = false;
    bool midcourse_enter_on_handover = true;
    std::string midcourse_config_file = "lib/midcourse_algorithm.ini";

    int px4_terminal_status_validity_ms = 200;
    int px4_terminal_start_timeout_ms = 200;
    int px4_terminal_status_timeout_ms = 1000;
    int px4_terminal_stop_timeout_ms = 4000;

    std::string e2e_config_file = "config/e2e/config/e2e.ini";
    double e2e_auto_track_distance_m = 200.0;
    int e2e_timeout_ms = 300000;
    int e2e_terminal_timeout_ms = 60000;
    int e2e_optical_loss_timeout_ms = 2000;
    int e2e_warmup_duration_ms = 2000;
    double e2e_v_max_m_s = 40.0;
    bool e2e_gaze_assist_enable = true;
    double e2e_caged_pitch_deg = -52.0;

    std::string onboard_terminal_config_dir = "lib";
    std::string onboard_terminal_config_file;
    int onboard_terminal_control_rate_hz = 50;
    int onboard_terminal_timeout_ms = 60000;
};

/// 计算飞控建连时实际请求的 ATTITUDE 遥测频率（Hz）。
/// 高响应机载制导分支取 max(fc_telemetry_rate_hz, fc_high_rate_attitude_hz)，其余分支取 fc_telemetry_rate_hz。
inline constexpr int effective_fc_attitude_rate_hz(const AppConfig& config) {
    if (!anti_uav_uses_high_rate_attitude(config.anti_uav_guidance_mode)) {
        return config.fc_telemetry_rate_hz;
    }
    return config.fc_high_rate_attitude_hz > config.fc_telemetry_rate_hz ? config.fc_high_rate_attitude_hz
                                                                         : config.fc_telemetry_rate_hz;
}

/// 根据吊舱型号（pod_model）解析公共导引头类型。
/// 未知或未配置型号返回 plane::common::SeekerType::Unknown。
inline plane::common::SeekerType seeker_type_for_pod_model(std::string_view pod_model) {
    return plane::common::seeker_type_for_model(pod_model);
}

/// 加载主配置和必填的部署预置。加载失败时保留原配置并返回 false。
/// 未提供地址列表时，从本机网卡获取地址以匹配预置中的唯一飞机。
bool load_config(const std::string& path, AppConfig& out,
                 const std::vector<std::string>* local_ipv4_addresses = nullptr);

/// 仅加载运行时可热更新的 logging.level；缺少该配置时返回默认 Info。
/// 加载失败时不修改 out，并通过 error 返回中文原因。
bool load_log_level(const std::string& path, spdlog::level::level_enum& out, std::string& error);

}  // namespace plane::core

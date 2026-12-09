#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "algorithm/midcourse_alg.h"
#include "core/log.h"
#include "message.h"

namespace plane::core {

inline constexpr int kMinMidcourseTargetHistorySize = 5;
inline constexpr int kMaxMidcourseTargetHistorySize = 30;

/// 中制导满足交班与自动锁定判断使用的算法输出信号。
enum class MidcourseHandoverSignal {
    HandoverReady,
    Following,
};

inline constexpr std::string_view midcourse_handover_signal_name(MidcourseHandoverSignal signal) {
    return signal == MidcourseHandoverSignal::Following ? "following" : "handover_ready";
}

/// 部署文件中的两轴导引头能力；调用中制导算法前再转换为 rad／rad/s。
struct TwoAxisGimbalDegreesConfig {
    double mount_yaw_deg = 0.0;
    double mount_pitch_deg = 0.0;
    double az_min_deg = 0.0;
    double az_max_deg = 0.0;
    double el_min_deg = 0.0;
    double el_max_deg = 0.0;
    double az_rate_max_deg_s = 0.0;
    double el_rate_max_deg_s = 0.0;
    double state_timeout_s = 0.0;
};

/// 运行配置；第一版系统参数与 SystemParam 对齐（ARCHITECTURE §7）。
struct AppConfig {
    plane::model::SystemParam system_param;
    std::string log_dir = "logs";
    int log_flush_interval_ms = kDefaultLogFlushIntervalMs;
    spdlog::level::level_enum log_level = spdlog::level::info;
    int state_report_period_ms = 1000;

    std::string board_ip;
    std::string pod_local_ip;
    std::string pod_model;
    std::string gimbal_config_file;
    std::optional<TwoAxisGimbalDegreesConfig> gimbal_degrees;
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
    int fc_telemetry_rate_hz = 30;  ///< 飞控核心运动遥测（位置、NED 速度、欧拉角姿态）请求频率（Hz）。
    double fc_route_speed_m_s = 5.0;
    double fc_attitude_rate_hz = 200.0;
    double fc_pos_vel_rate_hz = 60.0;

    /// 是否仿真飞机：udp 链路且 fc_udp_url 端口处于当前 SITL 的 14580-14589，
    /// 或兼容的旧端口 14280-14289 时置为 true，同时用于 AgentInfo.isSim。
    bool is_sim = false;

    int bt_update_rate_hz = 0;
    int bt_node_timeout_ms = 600000;
    int bt_mission_start_timeout_ms = 3000;  ///< 下发 StartMission 后等待进入 Mission 模式的启动确认超时（毫秒）
    double bt_height_adjust_tolerance_m = 1.0;

    double bt_tick_period_s() const { return bt_update_rate_hz > 0 ? 1.0 / bt_update_rate_hz : 0.0; }

    double alert_voltage_threshold_v = 21.0;

    int midcourse_init_timeout_ms = 30000;
    int midcourse_target_history_size = 0;
    int midcourse_target_timeout_ms = 0;
    MidcourseHandoverSignal midcourse_handover_signal = MidcourseHandoverSignal::HandoverReady;
    bool midcourse_use_px4_limits = false;
    bool terminal_guidance_enter_on_handover = true;
    int terminal_guidance_status_validity_ms = 200;
    int terminal_guidance_start_timeout_ms = 200;
    int terminal_guidance_status_timeout_ms = 1000;
    int terminal_guidance_stop_timeout_ms = 200;
    plane::algorithm::MidCourseConfig midcourse_algorithm = [](double tick_period_s) {
        plane::algorithm::MidCourseConfig config;
        config.max_horizontal_speed_m_s = 60.0;
        config.max_climb_speed_m_s = 20.0;
        config.max_descent_speed_m_s = 20.0;
        config.cmd_accel_max_m_s2 = 20.0;
        config.update_dt_s = tick_period_s;
        config.target_invalid_grace_s = 3.0;
        config.short_prediction_max_s = 20.0;
        config.control_output_mode = plane::algorithm::MidcourseControlMode::Velocity;
        config.yaw_mode = 1;
        config.enable_internal_terminal_confirmation = false;
        config.seeker_type = plane::algorithm::MidcourseSeekerType::TwoAxisGimbal;
        return config;
    }(bt_tick_period_s());

    std::string e2e_guidance_mode = "midcourse";
    std::string e2e_config_json = "config/e2e/config/gazebo_sim_aisheng_d75.json";
    double e2e_control_hz = 60.0;
    double e2e_warmup_s = 2.0;
    double e2e_v_max_m_s = 40.0;
    double e2e_auto_track_distance_m = 200.0;
    std::int64_t e2e_timeout_ms = 300000;
    bool e2e_gaze_assist_enable = true;
    double e2e_caged_pitch_deg = -52.0;
    std::string e2e_log_dir = "logs/e2e";
};

/// 根据机载部署预置中的吊舱品牌，解析中制导算法内部使用的导引头类型。
/// 仅支持已接入自动锁定能力的三款导引头；未知型号返回空值。
inline std::optional<plane::algorithm::MidcourseSeekerType> midcourse_seeker_type_for_pod_model(
    std::string_view pod_model) {
    using plane::algorithm::MidcourseSeekerType;
    if (pod_model == "jielian_a2416a") {
        return MidcourseSeekerType::Strapdown;
    }
    if (pod_model == "aisheng-d75" || pod_model == "zhongke_d80") {
        return MidcourseSeekerType::TwoAxisGimbal;
    }
    return std::nullopt;
}

/// 加载主配置和必填的部署预置。加载失败时保留原配置并返回 false。
/// 未提供地址列表时，从本机网卡获取地址以匹配预置中的唯一飞机。
bool load_config(const std::string& path, AppConfig& out,
                 const std::vector<std::string>* local_ipv4_addresses = nullptr);

/// 仅加载运行时可热更新的 logging.level；缺少该配置时返回默认 Info。
/// 加载失败时不修改 out，并通过 error 返回中文原因。
bool load_log_level(const std::string& path, spdlog::level::level_enum& out, std::string& error);

}  // namespace plane::core

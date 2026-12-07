#include "task/nodes/midcourse_controller.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <magic_enum/magic_enum.hpp>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "algorithm/midcourse_alg.h"
#include "communication/communication_events.h"
#include "core/log_value.h"
#include "core/time_utils.h"

namespace plane::task {
namespace {

constexpr std::int64_t kProgressLogIntervalMs = 5000;
constexpr std::int64_t kUpdateLogIntervalMs = 1000;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

plane::algorithm::TwoAxisGimbalConfig gimbal_config_for_algorithm(
    const plane::core::TwoAxisGimbalDegreesConfig& degrees) {
    plane::algorithm::TwoAxisGimbalConfig config;
    config.mount_yaw_rad = degrees.mount_yaw_deg * kDegToRad;
    config.mount_pitch_rad = degrees.mount_pitch_deg * kDegToRad;
    config.az_min_rad = degrees.az_min_deg * kDegToRad;
    config.az_max_rad = degrees.az_max_deg * kDegToRad;
    config.el_min_rad = degrees.el_min_deg * kDegToRad;
    config.el_max_rad = degrees.el_max_deg * kDegToRad;
    config.az_rate_max_rad_s = degrees.az_rate_max_deg_s * kDegToRad;
    config.el_rate_max_rad_s = degrees.el_rate_max_deg_s * kDegToRad;
    config.state_timeout_s = degrees.state_timeout_s;
    return config;
}

std::string geo_text(const plane::model::GeoPoint& value) {
    return fmt::format("{{latitude={:.6f} longitude={:.6f} height={:.1f} altitude={:.1f}}}", value.latitude,
                       value.longitude, value.height, value.altitude);
}

std::string measurement_text(const plane::algorithm::TargetMeasurement& value) {
    return fmt::format("{{geo={} timestamp_ms={}}}", geo_text(value.geo), value.timestamp_ms);
}

std::string history_text(const std::vector<plane::algorithm::TargetMeasurement>& history) {
    std::string text = "[";
    for (const auto& measurement : history) {
        if (text.size() > 1) text += ", ";
        text += measurement_text(measurement);
    }
    return text + "]";
}

std::string command_text(const plane::algorithm::MidcourseCommand& command) {
    if (const auto* value = std::get_if<plane::algorithm::VelocityAccelerationCommand>(&command.value)) {
        return fmt::format(
            "VelocityAccelerationCommand{{vn_m_s={:.2f} ve_m_s={:.2f} vd_m_s={:.2f} an_m_s2={:.2f} "
            "ae_m_s2={:.2f} ad_m_s2={:.2f} yaw_rad={}}}",
            plane::core::normalize_log_zero(value->vn_m_s, 2),
            plane::core::normalize_log_zero(value->ve_m_s, 2),
            plane::core::normalize_log_zero(value->vd_m_s, 2),
            plane::core::normalize_log_zero(value->an_m_s2, 2),
            plane::core::normalize_log_zero(value->ae_m_s2, 2),
            plane::core::normalize_log_zero(value->ad_m_s2, 2),
            value->yaw_rad
                ? fmt::format("{:.2f}", plane::core::normalize_log_zero(*value->yaw_rad, 2))
                : "nullopt");
    }
    if (const auto* value = std::get_if<plane::algorithm::AttitudeCommand>(&command.value)) {
        return fmt::format(
            "AttitudeCommand{{quat_body_to_ned=[{:.4f}, {:.4f}, {:.4f}, {:.4f}] "
            "thrust_body=[{:.3f}, {:.3f}, {:.3f}]}}",
            plane::core::normalize_log_zero(value->quat_body_to_ned[0], 4),
            plane::core::normalize_log_zero(value->quat_body_to_ned[1], 4),
            plane::core::normalize_log_zero(value->quat_body_to_ned[2], 4),
            plane::core::normalize_log_zero(value->quat_body_to_ned[3], 4),
            plane::core::normalize_log_zero(value->thrust_body[0], 3),
            plane::core::normalize_log_zero(value->thrust_body[1], 3),
            plane::core::normalize_log_zero(value->thrust_body[2], 3));
    }
    return "<无指令>";
}

std::string quaternion_text(const std::optional<std::array<double, 4>>& value) {
    if (!value) return "nullopt";
    return fmt::format("[{:.4f}, {:.4f}, {:.4f}, {:.4f}]",
                       plane::core::normalize_log_zero((*value)[0], 4),
                       plane::core::normalize_log_zero((*value)[1], 4),
                       plane::core::normalize_log_zero((*value)[2], 4),
                       plane::core::normalize_log_zero((*value)[3], 4));
}

std::optional<std::array<double, 4>> body_to_ned_quaternion(const plane::model::VehicleState& state) {
    const double roll = static_cast<double>(state.roll_deg) * kDegToRad;
    const double pitch = static_cast<double>(state.pitch_deg) * kDegToRad;
    const double yaw = static_cast<double>(state.yaw_deg) * kDegToRad;
    if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw)) {
        return std::nullopt;
    }
    const double cr = std::cos(roll * 0.5);
    const double sr = std::sin(roll * 0.5);
    const double cp = std::cos(pitch * 0.5);
    const double sp = std::sin(pitch * 0.5);
    const double cy = std::cos(yaw * 0.5);
    const double sy = std::sin(yaw * 0.5);
    return std::array<double, 4>{cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                                 cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
}

std::string gimbal_state_text(const plane::algorithm::TwoAxisGimbalState& state) {
    return fmt::format(
        "{{az_rad={:.2f} el_rad={:.2f} az_rate_rad_s={:.2f} el_rate_rad_s={:.2f} timestamp_ms={} valid={}}}",
        plane::core::normalize_log_zero(state.az_rad, 2), plane::core::normalize_log_zero(state.el_rad, 2),
        plane::core::normalize_log_zero(state.az_rate_rad_s, 2),
        plane::core::normalize_log_zero(state.el_rate_rad_s, 2), state.timestamp_ms, state.valid);
}

std::string gimbal_output_text(const plane::algorithm::TwoAxisGimbalCommand& output) {
    return fmt::format("{{mode={} az_rad={:.2f} el_rad={:.2f}}}", magic_enum::enum_name(output.mode),
                       plane::core::normalize_log_zero(output.az_rad, 2),
                       plane::core::normalize_log_zero(output.el_rad, 2));
}

std::string output_text(const plane::algorithm::MidCourseOutput& output) {
    return fmt::format(
        "{{cmd={{mode={} value={}}} eta_seconds={:.2f} following={} terminal_confirmed={} handover_ready={}}}",
        magic_enum::enum_name(output.cmd.mode), command_text(output.cmd),
        plane::core::normalize_log_zero(output.eta_seconds, 2), output.following, output.terminal_confirmed,
        output.handover_ready);
}

template <typename Enum>
std::string enum_name_or(Enum value, const char* fallback) {
    const auto name = magic_enum::enum_name(value);
    return name.empty() ? std::string(fallback) : std::string(name);
}

plane::model::MidcourseState to_midcourse_state(const plane::algorithm::MidcourseTelemetry& raw) {
    plane::model::MidcourseState state;
    state.seq = raw.seq;
    state.ned_origin = raw.ned_origin;
    state.target_age_s = raw.target_age_s;
    state.phase = enum_name_or(raw.phase, "Unknown");
    state.handover_feasible = raw.handover_feasible;
    state.handover_geo = raw.handover_geo;
    state.handover_vel_ned_m_s = raw.handover_vel_ned_m_s;
    state.handover_t_h_s = raw.handover_t_h_s;
    state.eta_s = raw.eta_s;
    state.handover_ready = raw.handover_ready;
    state.trajectory_kind = enum_name_or(raw.trajectory_kind, "None");
    state.trajectory_id = raw.trajectory_id;
    state.trajectory_t_s = raw.trajectory_t_s;
    state.trajectory_duration_s = raw.trajectory_duration_s;
    const std::size_t count =
        std::min<std::size_t>(raw.trajectory_point_count, plane::algorithm::kMidcourseTrajectoryMaxPoints);
    state.trajectory_point_count = static_cast<std::uint16_t>(count);
    state.trajectory_points.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
        const auto& src = raw.trajectory_points[index];
        state.trajectory_points.push_back(
            plane::model::MidcourseTrajectoryPoint{src.t_s, {src.pos_ned_m[0], src.pos_ned_m[1], src.pos_ned_m[2]}});
    }
    return state;
}

}  // namespace

struct MidcourseController::Impl {
    struct AlgorithmSession {
        plane::algorithm::MidcourseAlgorithm algorithm;
        std::optional<std::int64_t> last_update_log_ms;
        std::optional<std::int64_t> last_gimbal_log_ms;
        std::optional<std::int64_t> last_gimbal_warn_ms;
        std::optional<plane::algorithm::TwoAxisGimbalControlMode> last_gimbal_mode;
        std::optional<std::int64_t> last_handover_wait_log_ms;
        std::optional<std::int64_t> last_telemetry_warn_ms;
        bool handover_disabled_logged = false;
        bool gimbal_paused_for_tracking = false;
    };

    Impl(plane::core::EventBus& event_bus_value, const plane::core::AppConfig& config_value,
         plane::flight_control::FlightControlApi& flight_control_value, plane::state::StateStoreApi& state_store_value,
         plane::target::TargetStoreApi& target_store_value, plane::camera::CameraControlApi& camera_control_value)
        : event_bus(event_bus_value),
          config(config_value),
          flight_control(flight_control_value),
          state_store(state_store_value),
          target_store(target_store_value),
          camera_control(camera_control_value) {}

    void on_target(const plane::model::GcsTarget& target) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!session || locked_track_id.empty() || target.trackId != locked_track_id ||
            target.timestamp_ms <= last_measurement_timestamp_ms) {
            return;
        }
        pending_targets.push_back(target);
    }

    bool flush_pending_targets_locked(std::string& error) {
        std::sort(pending_targets.begin(), pending_targets.end(),
                  [](const auto& first, const auto& second) { return first.timestamp_ms < second.timestamp_ms; });
        for (const auto& target : pending_targets) {
            if (target.timestamp_ms <= last_measurement_timestamp_ms) continue;
            const plane::algorithm::TargetMeasurement measurement{target.geoPos, target.timestamp_ms};
            SPDLOG_INFO("中制导算法 MidcourseAlgorithm::updateTarget 输入: measurement={}",
                        measurement_text(measurement));
            error.clear();
            const bool updated = session->algorithm.updateTarget(measurement, error);
            SPDLOG_INFO("中制导算法 MidcourseAlgorithm::updateTarget 输出: 返回值={} error={}", updated, error);
            if (!updated) {
                error = "中制导 updateTarget 失败: " + error;
                pending_targets.clear();
                return false;
            }
            last_measurement_timestamp_ms = target.timestamp_ms;
            if (!target_update_logged) {
                target_update_logged = true;
                SPDLOG_INFO("中制导算法首次增量量测更新: trackId={} timestamp_ms={}", target.trackId,
                            target.timestamp_ms);
            }
        }
        pending_targets.clear();
        return true;
    }

    bool resolve_track_locked(std::string& error) {
        if (!locked_track_id.empty()) {
            return true;
        }
        if (!requested_track_id.empty()) {
            locked_track_id = requested_track_id;
            return true;
        }
        const auto targets = target_store.gcs_targets();
        if (targets.empty()) {
            return false;
        }
        if (targets.size() != 1) {
            error = "targetTrackId 为空且当前靶机目标数不为 1";
            return false;
        }
        locked_track_id = targets.front().trackId;
        target_store.lock_required_gcs_target(locked_track_id);
        SPDLOG_INFO("中制导自动锁定唯一靶机目标: trackId={}", locked_track_id);
        return true;
    }

    bool check_target_timeout_locked(std::string& error) const {
        std::optional<std::int64_t> received_ms;
        if (!locked_track_id.empty()) {
            received_ms = target_store.gcs_target_updates_after(locked_track_id, target_revision).last_received_ms;
        }
        const auto age_ms = plane::core::now_ms() - received_ms.value_or(start_ms);
        if (age_ms <= config.midcourse_target_timeout_ms) {
            return true;
        }
        const char* reason = !received_ms ? "本次会话从未收到" : "目标更新中断";
        error = fmt::format("中制导目标雷达信息超时: trackId={} 未更新时长={}毫秒 target_timeout_ms={}（{}）",
                            locked_track_id.empty() ? "<自动>" : locked_track_id, age_ms,
                            config.midcourse_target_timeout_ms, reason);
        return false;
    }

    bool initialize_locked(std::string& error) {
        if (!effective_config) {
            auto algorithm_config = config.midcourse_algorithm;
            const auto seeker_type = plane::core::midcourse_seeker_type_for_pod_model(config.pod_model);
            if (!seeker_type) {
                error = "无法根据 pod_model 设置中制导导引头类型: pod_model=" +
                        (config.pod_model.empty() ? std::string("<空>") : config.pod_model);
                return false;
            }
            algorithm_config.seeker_type = *seeker_type;
            if (*seeker_type == plane::algorithm::MidcourseSeekerType::TwoAxisGimbal) {
                if (!config.gimbal_degrees) {
                    error = "缺少 pod_model 对应的两轴导引头角度参数: pod_model=" + config.pod_model;
                    return false;
                }
                algorithm_config.gimbal = gimbal_config_for_algorithm(*config.gimbal_degrees);
            }
            if (config.midcourse_use_px4_limits) {
                plane::flight_control::FlightControlParams flight_params;
                if (!flight_control.get_cached_flight_control_params(flight_params, error)) {
                    return false;
                }
                algorithm_config.max_horizontal_speed_m_s = flight_params.mpc_xy_vel_max;
                algorithm_config.max_climb_speed_m_s = flight_params.mpc_z_vel_max_up;
                algorithm_config.max_descent_speed_m_s = flight_params.mpc_z_vel_max_dn;
                algorithm_config.cmd_accel_max_m_s2 = flight_params.mpc_acc_hor_max;
            }
            const std::string validation_error = algorithm_config.validate();
            if (!validation_error.empty()) {
                error = "中制导配置校验失败: " + validation_error;
                return false;
            }
            effective_config = algorithm_config;
        }
        const bool resolved = resolve_track_locked(error);
        if (!error.empty() || !check_target_timeout_locked(error) || !resolved) {
            return false;
        }
        if (initialized) {
            return true;
        }
        const std::vector<plane::model::GcsTarget> history =
            target_store.gcs_target_updates_after(locked_track_id, target_revision).history;
        const auto required_history_size = static_cast<std::size_t>(config.midcourse_target_history_size);
        if (history.size() < required_history_size) {
            return false;
        }
        const auto terminal_status = flight_control.terminal_guidance_status();
        const auto terminal_status_now = std::chrono::steady_clock::now();
        const bool terminal_status_valid = terminal_status &&
                                           terminal_status->received_at != std::chrono::steady_clock::time_point{} &&
                                           terminal_status->received_at <= terminal_status_now &&
                                           terminal_status_now - terminal_status->received_at <=
                                               std::chrono::milliseconds(config.terminal_guidance_status_validity_ms);
        if (!terminal_status_valid ||
            terminal_status->state != plane::flight_control::TerminalGuidanceState::NotStarted) {
            SPDLOG_WARN("中制导启动时飞控末制导状态异常，继续启动 Offboard: 状态在有效期内={} ready={} state={}",
                        terminal_status_valid, terminal_status ? terminal_status->ready : false,
                        terminal_status ? magic_enum::enum_name(terminal_status->state) : "<无>");
        }
        const auto first = history.end() - static_cast<std::ptrdiff_t>(required_history_size);
        std::vector<plane::model::GcsTarget> init_history(first, history.end());
        for (std::size_t index = 1; index < init_history.size(); ++index) {
            if (init_history[index].timestamp_ms <= init_history[index - 1].timestamp_ms) {
                error = "中制导初始化历史时间戳未严格递增";
                return false;
            }
        }
        std::vector<plane::algorithm::TargetMeasurement> measurements;
        measurements.reserve(init_history.size());
        for (const auto& target : init_history) {
            measurements.push_back({target.geoPos, target.timestamp_ms});
        }
        const plane::model::VehicleState own = state_store.own_state();
        const auto& algorithm_config = *effective_config;
        if (!check_target_timeout_locked(error)) {
            return false;
        }
        SPDLOG_INFO(
            "中制导算法 MidcourseAlgorithm::init 输入: history={} ned_ref={} trackId={} use_px4_limits={} "
            "max_horizontal_speed_m_s={:.2f} max_climb_speed_m_s={:.2f} max_descent_speed_m_s={:.2f} "
            "vehicle_mass_kg={} max_thrust_n={} cmd_accel_max_m_s2={:.2f} update_dt_s={} "
            "target_invalid_grace_s={} control_output_mode={} "
            "hover_brake_accel_m_s2={:.2f} yaw_mode={} yaw_rate_max_deg_s={:.2f} "
            "enable_internal_terminal_confirmation={} "
            "seeker_type={} gimbal.mount_yaw_rad={:.2f} gimbal.mount_pitch_rad={:.2f} "
            "gimbal.az_min_rad={:.2f} gimbal.az_max_rad={:.2f} gimbal.el_min_rad={:.2f} "
            "gimbal.el_max_rad={:.2f} gimbal.az_rate_max_rad_s={:.2f} gimbal.el_rate_max_rad_s={:.2f} "
            "gimbal.state_timeout_s={} "
            "half_fov_deg={:.2f} r_capture_min_m={} r_capture_max_m={} r_capture_nominal_m={} capture_discount={} "
            "sigma_dot_max_deg_s={:.2f} speed_ratio={} tol_pos_m={} tol_vel_m={:.2f} "
            "tol_accel_m_s2={:.2f} min_altitude_m={} "
            "use_cost_search={} w_time={} w_speed={} w_accel={} platform_direction_count={} "
            "handover_terminal_weight={} replan_period_s={} replan_freeze_s={} short_prediction_max_s={} "
            "mode_hysteresis={} "
            "mode_dwell_s={} anchor_smooth_max_m={} anchor_smooth_speed_k={} "
            "track_gain_k={} track_gain_d={} track_max_corr={:.2f} recovery_gain_k={} recovery_margin_m={} "
            "recovery_exit_hold_s={} recovery_vz_deadband_m_s={:.2f} recovery_altitude_tolerance_m={} "
            "follow_gain_k={} follow_ref_natural_freq={} follow_ref_damping_ratio={} "
            "follow_ref_max_accel_m_s2={:.2f} follow_ref_max_speed_m_s={:.2f} "
            "confirm_boresight_deg={:.2f} confirm_rate_deg_s={:.2f} confirm_hold_s={} "
            "handover_ready_hold_s={} handover_ready_exit_scale={}",
            history_text(measurements), geo_text(own.startPos), locked_track_id, config.midcourse_use_px4_limits,
            plane::core::normalize_log_zero(algorithm_config.max_horizontal_speed_m_s, 2),
            plane::core::normalize_log_zero(algorithm_config.max_climb_speed_m_s, 2),
            plane::core::normalize_log_zero(algorithm_config.max_descent_speed_m_s, 2),
            algorithm_config.vehicle_mass_kg, algorithm_config.max_thrust_n,
            plane::core::normalize_log_zero(algorithm_config.cmd_accel_max_m_s2, 2), algorithm_config.update_dt_s,
            algorithm_config.target_invalid_grace_s, magic_enum::enum_name(algorithm_config.control_output_mode),
            plane::core::normalize_log_zero(algorithm_config.hover_brake_accel_m_s2, 2), algorithm_config.yaw_mode,
            plane::core::normalize_log_zero(algorithm_config.yaw_rate_max_deg_s, 2),
            algorithm_config.enable_internal_terminal_confirmation, magic_enum::enum_name(algorithm_config.seeker_type),
            plane::core::normalize_log_zero(algorithm_config.gimbal.mount_yaw_rad, 2),
            plane::core::normalize_log_zero(algorithm_config.gimbal.mount_pitch_rad, 2),
            plane::core::normalize_log_zero(algorithm_config.gimbal.az_min_rad, 2),
            plane::core::normalize_log_zero(algorithm_config.gimbal.az_max_rad, 2),
            plane::core::normalize_log_zero(algorithm_config.gimbal.el_min_rad, 2),
            plane::core::normalize_log_zero(algorithm_config.gimbal.el_max_rad, 2),
            plane::core::normalize_log_zero(algorithm_config.gimbal.az_rate_max_rad_s, 2),
            plane::core::normalize_log_zero(algorithm_config.gimbal.el_rate_max_rad_s, 2),
            algorithm_config.gimbal.state_timeout_s,
            plane::core::normalize_log_zero(algorithm_config.half_fov_deg, 2),
            algorithm_config.r_capture_min_m, algorithm_config.r_capture_max_m,
            algorithm_config.r_capture_nominal_m, algorithm_config.capture_discount,
            plane::core::normalize_log_zero(algorithm_config.sigma_dot_max_deg_s, 2), algorithm_config.speed_ratio,
            algorithm_config.tol_pos_m, plane::core::normalize_log_zero(algorithm_config.tol_vel_m, 2),
            plane::core::normalize_log_zero(algorithm_config.tol_accel_m_s2, 2), algorithm_config.min_altitude_m,
            algorithm_config.use_cost_search, algorithm_config.w_time, algorithm_config.w_speed,
            algorithm_config.w_accel, algorithm_config.platform_direction_count,
            algorithm_config.handover_terminal_weight, algorithm_config.replan_period_s,
            algorithm_config.replan_freeze_s, algorithm_config.short_prediction_max_s,
            algorithm_config.mode_hysteresis, algorithm_config.mode_dwell_s,
            algorithm_config.anchor_smooth_max_m, algorithm_config.anchor_smooth_speed_k,
            algorithm_config.track_gain_k, algorithm_config.track_gain_d,
            plane::core::normalize_log_zero(algorithm_config.track_max_corr, 2),
            algorithm_config.recovery_gain_k, algorithm_config.recovery_margin_m,
            algorithm_config.recovery_exit_hold_s,
            plane::core::normalize_log_zero(algorithm_config.recovery_vz_deadband_m_s, 2),
            algorithm_config.recovery_altitude_tolerance_m,
            algorithm_config.follow_gain_k, algorithm_config.follow_ref_natural_freq,
            algorithm_config.follow_ref_damping_ratio,
            plane::core::normalize_log_zero(algorithm_config.follow_ref_max_accel_m_s2, 2),
            plane::core::normalize_log_zero(algorithm_config.follow_ref_max_speed_m_s, 2),
            plane::core::normalize_log_zero(algorithm_config.confirm_boresight_deg, 2),
            plane::core::normalize_log_zero(algorithm_config.confirm_rate_deg_s, 2), algorithm_config.confirm_hold_s,
            algorithm_config.handover_ready_hold_s, algorithm_config.handover_ready_exit_scale);
        error.clear();
        const bool initialized_algorithm = session->algorithm.init(measurements, own.startPos, algorithm_config, error);
        SPDLOG_INFO("中制导算法 MidcourseAlgorithm::init 输出: 返回值={} error={}", initialized_algorithm, error);
        if (!initialized_algorithm) {
            error = "中制导 init 失败: " + error;
            return false;
        }
        last_measurement_timestamp_ms = init_history.back().timestamp_ms;
        initialized = true;
        if (algorithm_config.seeker_type == plane::algorithm::MidcourseSeekerType::TwoAxisGimbal) {
            camera_control.begin_task_gimbal_control();
            task_gimbal_control_started = true;
        }
        SPDLOG_INFO("中制导初始化完成: trackId={} history_size={} update_dt_s={:.3f}", locked_track_id,
                    init_history.size(), algorithm_config.update_dt_s);
        return true;
    }

    void end_task_gimbal_control_locked() {
        if (!task_gimbal_control_started) {
            return;
        }
        camera_control.end_task_gimbal_control();
        task_gimbal_control_started = false;
    }

    void set_task_gimbal_angles_locked(std::optional<plane::camera::TaskGimbalAngles> angles) {
        if (!task_gimbal_control_started || task_gimbal_manual_override) {
            return;
        }
        if (camera_control.set_task_gimbal_angles(std::move(angles))) {
            return;
        }
        task_gimbal_manual_override = true;
        end_task_gimbal_control_locked();
        SPDLOG_INFO("人工吊舱机械指令已接管，本次中制导停止算法云台控制");
    }

    void update_gimbal_locked(const plane::algorithm::MidcourseVehicleState& vehicle, std::int64_t now) {
        if (!effective_config ||
            effective_config->seeker_type != plane::algorithm::MidcourseSeekerType::TwoAxisGimbal ||
            !task_gimbal_control_started || task_gimbal_manual_override) {
            return;
        }
        if (camera_control.tracking_valid()) {
            if (!session->gimbal_paused_for_tracking) {
                session->gimbal_paused_for_tracking = true;
                SPDLOG_INFO("导引头已处于有效跟踪状态，暂停中制导云台角度控制");
            }
            set_task_gimbal_angles_locked(std::nullopt);
            return;
        }
        if (session->gimbal_paused_for_tracking) {
            session->gimbal_paused_for_tracking = false;
            session->last_gimbal_log_ms.reset();
            SPDLOG_INFO("导引头未处于有效跟踪状态，恢复中制导云台角度控制");
        }
        plane::algorithm::TwoAxisGimbalState state;
        if (const auto raw = camera_control.gimbal_state()) {
            state.az_rad = raw->yaw_deg * kDegToRad;
            state.el_rad = raw->pitch_deg * kDegToRad;
            state.az_rate_rad_s = raw->yaw_rate_deg_s * kDegToRad;
            state.el_rate_rad_s = raw->pitch_rate_deg_s * kDegToRad;
            state.timestamp_ms = raw->timestamp_ms;
            state.valid = true;
        }

        plane::algorithm::TwoAxisGimbalCommand output;
        std::string gimbal_error;
        const bool updated = session->algorithm.updateGimbal(vehicle, state, output, gimbal_error);
        const bool known_mode = output.mode == plane::algorithm::TwoAxisGimbalControlMode::Hold ||
                                output.mode == plane::algorithm::TwoAxisGimbalControlMode::AngleTrack;
        const bool valid_angles = output.mode != plane::algorithm::TwoAxisGimbalControlMode::AngleTrack ||
                                  (std::isfinite(output.az_rad) && std::isfinite(output.el_rad));
        const bool valid_output = updated && known_mode && valid_angles;
        if (!valid_output && gimbal_error.empty()) {
            gimbal_error = known_mode ? "AngleTrack 角度必须为有限数" : "未知 TwoAxisGimbalControlMode";
        }

        const bool mode_changed = valid_output &&
                                  (!session->last_gimbal_mode || *session->last_gimbal_mode != output.mode);
        const bool periodic_log = !session->last_gimbal_log_ms ||
                                  now - *session->last_gimbal_log_ms >= kUpdateLogIntervalMs;
        if (valid_output && (periodic_log || mode_changed)) {
            SPDLOG_INFO(
                "中制导算法 MidcourseAlgorithm::updateGimbal 输入: vehicle={{geoPos={} startPos={} "
                "vn_m_s={:.2f} ve_m_s={:.2f} vd_m_s={:.2f} yaw_rad={:.2f} quat_body_to_ned={}}} "
                "gimbal_state={}",
                geo_text(vehicle.geoPos), geo_text(vehicle.startPos),
                plane::core::normalize_log_zero(vehicle.vn_m_s, 2),
                plane::core::normalize_log_zero(vehicle.ve_m_s, 2),
                plane::core::normalize_log_zero(vehicle.vd_m_s, 2),
                plane::core::normalize_log_zero(vehicle.yaw_rad.value_or(0.0), 2),
                quaternion_text(vehicle.quat_body_to_ned), gimbal_state_text(state));
            if (output.mode == plane::algorithm::TwoAxisGimbalControlMode::AngleTrack) {
                const plane::camera::TaskGimbalAngles angles{output.az_rad * kRadToDeg,
                                                              output.el_rad * kRadToDeg};
                SPDLOG_INFO(
                    "中制导算法 MidcourseAlgorithm::updateGimbal 输出: 返回值=true output={} "
                    "pod_angles={{yaw_deg={:.2f} pitch_deg={:.2f}}} error={}",
                    gimbal_output_text(output), plane::core::normalize_log_zero(angles.yaw_deg, 2),
                    plane::core::normalize_log_zero(angles.pitch_deg, 2), gimbal_error);
            } else {
                SPDLOG_INFO(
                    "中制导算法 MidcourseAlgorithm::updateGimbal 输出: 返回值=true output={} "
                    "pod_angles=nullopt error={}",
                    gimbal_output_text(output), gimbal_error);
            }
            session->last_gimbal_log_ms = now;
        } else if (!valid_output &&
                   (!session->last_gimbal_warn_ms ||
                    now - *session->last_gimbal_warn_ms >= kUpdateLogIntervalMs)) {
            SPDLOG_WARN(
                "中制导算法 MidcourseAlgorithm::updateGimbal 输入: vehicle={{geoPos={} startPos={} "
                "vn_m_s={:.2f} ve_m_s={:.2f} vd_m_s={:.2f} yaw_rad={:.2f} quat_body_to_ned={}}} "
                "gimbal_state={}",
                geo_text(vehicle.geoPos), geo_text(vehicle.startPos),
                plane::core::normalize_log_zero(vehicle.vn_m_s, 2),
                plane::core::normalize_log_zero(vehicle.ve_m_s, 2),
                plane::core::normalize_log_zero(vehicle.vd_m_s, 2),
                plane::core::normalize_log_zero(vehicle.yaw_rad.value_or(0.0), 2),
                quaternion_text(vehicle.quat_body_to_ned), gimbal_state_text(state));
            SPDLOG_WARN(
                "中制导算法 MidcourseAlgorithm::updateGimbal 输出: 返回值={} output=<无有效输出> "
                "pod_angles=nullopt error={}",
                updated, gimbal_error);
            session->last_gimbal_warn_ms = now;
        }

        if (valid_output) {
            session->last_gimbal_mode = output.mode;
        }
        if (!valid_output || output.mode == plane::algorithm::TwoAxisGimbalControlMode::Hold) {
            set_task_gimbal_angles_locked(std::nullopt);
            return;
        }
        set_task_gimbal_angles_locked(plane::camera::TaskGimbalAngles{output.az_rad * kRadToDeg,
                                                                      output.el_rad * kRadToDeg});
    }

    void refresh_telemetry_locked(std::int64_t now) {
        plane::algorithm::MidcourseTelemetry telemetry;
        std::string telemetry_error;
        if (session->algorithm.getTelemetry(telemetry, telemetry_error)) {
            latest_state = to_midcourse_state(telemetry);
            return;
        }
        auto& last_warn_ms = session->last_telemetry_warn_ms;
        if (!last_warn_ms || now - *last_warn_ms >= kUpdateLogIntervalMs) {
            SPDLOG_WARN("中制导算法 MidcourseAlgorithm::getTelemetry 失败: error={}", telemetry_error);
            last_warn_ms = now;
        }
    }

    plane::core::EventBus& event_bus;
    const plane::core::AppConfig& config;
    plane::flight_control::FlightControlApi& flight_control;
    plane::state::StateStoreApi& state_store;
    plane::target::TargetStoreApi& target_store;
    plane::camera::CameraControlApi& camera_control;
    mutable std::mutex mutex;
    bool subscribed = false;
    bool initialized = false;
    bool target_update_logged = false;
    bool task_auto_lock_requested = false;
    bool task_gimbal_control_started = false;
    bool task_gimbal_manual_override = false;
    std::string requested_track_id;
    std::string locked_track_id;
    std::int64_t start_ms = 0;
    std::uint64_t target_revision = 0;
    std::int64_t last_progress_log_ms = 0;
    std::int64_t last_measurement_timestamp_ms = 0;
    std::vector<plane::model::GcsTarget> pending_targets;
    std::optional<plane::algorithm::MidCourseConfig> effective_config;
    std::optional<AlgorithmSession> session;
    std::optional<plane::model::MidcourseState> latest_state;
};

MidcourseController::MidcourseController(plane::core::EventBus& event_bus, const plane::core::AppConfig& config,
                                         plane::flight_control::FlightControlApi& flight_control,
                                         plane::state::StateStoreApi& state_store,
                                         plane::target::TargetStoreApi& target_store,
                                         plane::camera::CameraControlApi& camera_control)
    : impl_(std::make_unique<Impl>(event_bus, config, flight_control, state_store, target_store, camera_control)) {}

MidcourseController::~MidcourseController() { stop(); }

void MidcourseController::start() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->subscribed) {
        return;
    }
    impl_->event_bus.subscribe<plane::model::GcsTarget>(
        plane::communication::events::kGcsTargetReceived,
        [impl = impl_.get()](const plane::model::GcsTarget& target) { impl->on_target(target); });
    impl_->subscribed = true;
}

bool MidcourseController::begin(const std::string& requested_track_id,
                                std::uint64_t target_history_start_revision, std::string& error) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->config.midcourse_target_timeout_ms <= 0) {
        error = "中制导配置非法: target_timeout_ms 必须为正整数";
        return false;
    }
    if (impl_->config.midcourse_target_history_size < plane::core::kMinMidcourseTargetHistorySize ||
        impl_->config.midcourse_target_history_size > plane::core::kMaxMidcourseTargetHistorySize) {
        error = "中制导配置非法: target_history_size 必须为 5 到 30 的整数";
        return false;
    }
    if (impl_->config.midcourse_init_timeout_ms <= 0 || impl_->config.bt_update_rate_hz <= 0) {
        error = "中制导配置非法";
        return false;
    }
    impl_->end_task_gimbal_control_locked();
    impl_->initialized = false;
    impl_->target_update_logged = false;
    impl_->task_auto_lock_requested = false;
    impl_->task_gimbal_manual_override = false;
    impl_->requested_track_id = requested_track_id;
    impl_->locked_track_id.clear();
    impl_->pending_targets.clear();
    impl_->target_revision = target_history_start_revision;
    impl_->start_ms = plane::core::now_ms();
    impl_->last_progress_log_ms = impl_->start_ms - kProgressLogIntervalMs;
    impl_->last_measurement_timestamp_ms = 0;
    impl_->effective_config.reset();
    impl_->latest_state.reset();
    impl_->session.emplace();
    SPDLOG_INFO(
        "中制导会话启动: requested_track_id={} target_history_start_revision={} target_history_size={} "
        "target_timeout_ms={} handover_signal={}",
        requested_track_id.empty() ? "<自动>" : requested_track_id, impl_->target_revision,
        impl_->config.midcourse_target_history_size, impl_->config.midcourse_target_timeout_ms,
        plane::core::midcourse_handover_signal_name(impl_->config.midcourse_handover_signal));
    return true;
}

MidcourseController::TickResult MidcourseController::tick(std::string& error) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->session) {
        error = "中制导会话未启动";
        return TickResult::Failure;
    }
    {
        std::string init_error;
        if (!impl_->initialize_locked(init_error)) {
            if (!init_error.empty()) {
                error = init_error;
                return TickResult::Failure;
            }
            const std::int64_t now = plane::core::now_ms();
            if (now - impl_->start_ms > impl_->config.midcourse_init_timeout_ms) {
                const std::size_t count = impl_->locked_track_id.empty()
                                              ? 0
                                              : impl_->target_store
                                                    .gcs_target_updates_after(impl_->locked_track_id,
                                                                              impl_->target_revision)
                                                    .history.size();
                error = fmt::format("等待中制导 {} 帧雷达历史超时，当前 {}/{}",
                                    impl_->config.midcourse_target_history_size, count,
                                    impl_->config.midcourse_target_history_size);
                return TickResult::Failure;
            }
            if (now - impl_->last_progress_log_ms >= kProgressLogIntervalMs) {
                impl_->last_progress_log_ms = now;
                const std::size_t count = impl_->locked_track_id.empty()
                                              ? 0
                                              : impl_->target_store
                                                    .gcs_target_updates_after(impl_->locked_track_id,
                                                                              impl_->target_revision)
                                                    .history.size();
                SPDLOG_INFO(
                    "等待中制导雷达历史: trackId={} history_size={}/{} elapsed_ms={} remaining_ms={}",
                    impl_->locked_track_id.empty() ? "<自动>" : impl_->locked_track_id, count,
                    impl_->config.midcourse_target_history_size, now - impl_->start_ms,
                    impl_->config.midcourse_init_timeout_ms - (now - impl_->start_ms));
            }
            return TickResult::Running;
        }
    }

    const plane::model::VehicleState own = impl_->state_store.own_state();
    if (!std::isfinite(static_cast<double>(own.yaw_deg))) {
        impl_->latest_state.reset();
        error = "中制导本机实际航向 yaw_deg 必须为有限数";
        return TickResult::Failure;
    }
    const bool uses_two_axis_gimbal =
        impl_->effective_config &&
        impl_->effective_config->seeker_type == plane::algorithm::MidcourseSeekerType::TwoAxisGimbal;
    const plane::algorithm::MidcourseVehicleState vehicle{
        own.geoPos, own.startPos, own.vn_m_s, own.ve_m_s, own.vd_m_s,
        static_cast<double>(own.yaw_deg) * kDegToRad,
        uses_two_axis_gimbal ? body_to_ned_quaternion(own) : std::nullopt};
    if (!impl_->check_target_timeout_locked(error)) {
        impl_->latest_state.reset();
        return TickResult::Failure;
    }
    plane::algorithm::MidCourseOutput output;
    error.clear();
    const bool updated = impl_->session->algorithm.update(vehicle, output, error);
    const std::int64_t now = plane::core::now_ms();
    auto& last_update_log_ms = impl_->session->last_update_log_ms;
    const auto handover_signal = impl_->config.midcourse_handover_signal;
    const auto handover_signal_name = plane::core::midcourse_handover_signal_name(handover_signal);
    const bool midcourse_ready = handover_signal == plane::core::MidcourseHandoverSignal::Following
                                     ? output.following
                                     : output.handover_ready;
    const bool first_midcourse_ready = updated && midcourse_ready && !impl_->task_auto_lock_requested;
    if (!updated || !last_update_log_ms || now - *last_update_log_ms >= kUpdateLogIntervalMs ||
        first_midcourse_ready) {
        SPDLOG_INFO(
            "中制导算法 MidcourseAlgorithm::update 输入: "
            "vehicle={{geoPos={} startPos={} vn_m_s={:.2f} ve_m_s={:.2f} vd_m_s={:.2f} yaw_rad={:.2f} "
            "quat_body_to_ned={}}}",
            geo_text(vehicle.geoPos), geo_text(vehicle.startPos),
            plane::core::normalize_log_zero(vehicle.vn_m_s, 2),
            plane::core::normalize_log_zero(vehicle.ve_m_s, 2),
            plane::core::normalize_log_zero(vehicle.vd_m_s, 2),
            plane::core::normalize_log_zero(*vehicle.yaw_rad, 2), quaternion_text(vehicle.quat_body_to_ned));
        SPDLOG_INFO("中制导算法 MidcourseAlgorithm::update 输出: 返回值={} output={} error={}", updated,
                    updated ? output_text(output) : "<无有效输出>", error);
        if (updated && midcourse_ready) {
            SPDLOG_INFO("中制导已具备交接: handover_signal={}", handover_signal_name);
        }
        last_update_log_ms = now;
    }
    if (!updated) {
        impl_->latest_state.reset();
        error = "中制导 update 失败: " + error;
        return TickResult::Failure;
    }
    if (first_midcourse_ready) {
        impl_->camera_control.set_task_auto_lock_enabled(true);
        impl_->task_auto_lock_requested = true;
        SPDLOG_INFO("中制导已请求导引头自动锁定");
    }
    if (!impl_->check_target_timeout_locked(error)) {
        impl_->latest_state.reset();
        return TickResult::Failure;
    }
    const auto* velocity = std::get_if<plane::algorithm::VelocityAccelerationCommand>(&output.cmd.value);
    const auto* attitude = std::get_if<plane::algorithm::AttitudeCommand>(&output.cmd.value);
    bool sent;
    if ((output.cmd.mode == plane::algorithm::MidcourseControlMode::VelocityAcceleration ||
         output.cmd.mode == plane::algorithm::MidcourseControlMode::Velocity) &&
        velocity) {
        plane::model::NedVelocity command;
        command.north_m_s = velocity->vn_m_s;
        command.east_m_s = velocity->ve_m_s;
        command.down_m_s = velocity->vd_m_s;
        command.yaw_deg = velocity->yaw_rad ? *velocity->yaw_rad * kRadToDeg : static_cast<double>(own.yaw_deg);
        sent = impl_->flight_control.set_ned_velocity(command, error);
    } else if (output.cmd.mode == plane::algorithm::MidcourseControlMode::Attitude && attitude) {
        sent = impl_->flight_control.set_attitude(*attitude, error);
    } else {
        impl_->latest_state.reset();
        error = "中制导算法输出模式与指令类型不一致";
        return TickResult::Failure;
    }
    if (!sent) {
        impl_->latest_state.reset();
        error = "中制导飞控指令执行失败: " + error;
        return TickResult::Failure;
    }
    if (first_midcourse_ready) {
        SPDLOG_INFO("导引头自动锁定触发拍中制导设定值已下发");
    }
    impl_->refresh_telemetry_locked(now);
    if (midcourse_ready) {
        const auto status = impl_->flight_control.terminal_guidance_status();
        const auto received_now = std::chrono::steady_clock::now();
        const bool status_in_effect = status &&
                                      status->received_at != std::chrono::steady_clock::time_point{} &&
                                      status->received_at <= received_now &&
                                      received_now - status->received_at <=
                                          std::chrono::milliseconds(impl_->config.terminal_guidance_status_validity_ms);
        const bool terminal_ready = status_in_effect && status->ready &&
                                    status->state == plane::flight_control::TerminalGuidanceState::NotStarted;
        if (terminal_ready && impl_->config.terminal_guidance_enter_on_handover) {
            SPDLOG_INFO("中末制导交班条件满足: {}=true ready=true state=NotStarted", handover_signal_name);
            impl_->end_task_gimbal_control_locked();
            impl_->latest_state.reset();
            impl_->flight_control.release_offboard_setpoints();
            if (!impl_->flight_control.start_terminal_guidance(status->link_generation, error)) {
                error = "末制导 Start 下发失败: " + error;
                return TickResult::Failure;
            }
            SPDLOG_INFO("末制导 Start 已首次下发");
            return TickResult::Handover;
        }
        if (!terminal_ready) {
            impl_->session->handover_disabled_logged = false;
            auto& last_log_ms = impl_->session->last_handover_wait_log_ms;
            if (!last_log_ms || now - *last_log_ms >= kUpdateLogIntervalMs) {
                SPDLOG_INFO("中制导已允许交班，等待飞控末制导条件: 状态在有效期内={} ready={} state={}",
                            status_in_effect, status ? status->ready : false,
                            status ? std::string(magic_enum::enum_name(status->state)) : "<无状态>");
                last_log_ms = now;
            }
        } else if (!impl_->session->handover_disabled_logged) {
            SPDLOG_INFO(
                "中末制导交班条件已满足，但 terminal_guidance.enter_on_handover=false，中制导将持续运行");
            impl_->session->handover_disabled_logged = true;
        }
    } else {
        impl_->session->handover_disabled_logged = false;
    }
    impl_->update_gimbal_locked(vehicle, now);
    if (!impl_->flush_pending_targets_locked(error)) {
        impl_->latest_state.reset();
        return TickResult::Failure;
    }
    return TickResult::Running;
}

void MidcourseController::stop() {
    if (!impl_) {
        return;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->end_task_gimbal_control_locked();
    impl_->initialized = false;
    impl_->target_update_logged = false;
    impl_->requested_track_id.clear();
    impl_->locked_track_id.clear();
    impl_->pending_targets.clear();
    impl_->last_measurement_timestamp_ms = 0;
    impl_->effective_config.reset();
    impl_->latest_state.reset();
    impl_->task_gimbal_manual_override = false;
    impl_->session.reset();
}

std::optional<plane::model::MidcourseState> MidcourseController::latest_state() const {
    if (!impl_) {
        return std::nullopt;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->latest_state;
}

}  // namespace plane::task

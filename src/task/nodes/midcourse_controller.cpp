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

std::string geo_text(const plane::common::GeoPoint& value) {
    return fmt::format("{{latitude={:.6f} longitude={:.6f} height={:.1f} altitude={:.1f}}}", value.latitude,
                       value.longitude, value.height, value.altitude);
}

std::string measurement_text(const plane::common::TargetMeasurement& value) {
    return fmt::format("{{geo_pos={} timestamp_ms={}}}", geo_text(value.geo_pos), value.timestamp_ms);
}

std::string history_text(const std::vector<plane::common::TargetMeasurement>& history) {
    std::string text = "[";
    for (const auto& measurement : history) {
        if (text.size() > 1) text += ", ";
        text += measurement_text(measurement);
    }
    return text + "]";
}

std::string yaw_command_text(const plane::common::YawCommand& yaw) {
    if (yaw.mode == plane::common::YawMode::Angle) {
        return fmt::format("{{mode=Angle yaw_rad={:.2f}}}", plane::core::normalize_log_zero(yaw.yaw_rad, 2));
    }
    if (yaw.mode == plane::common::YawMode::Rate) {
        return fmt::format("{{mode=Rate yaw_rate_rad_s={:.2f}}}",
                           plane::core::normalize_log_zero(yaw.yaw_rate_rad_s, 2));
    }
    return "{mode=None}";
}

std::string command_text(const plane::common::ControlCommand& command) {
    if (const auto* value = std::get_if<plane::common::VelocityCommand>(&command.value)) {
        const std::string accel_text =
            value->accel_feedforward_m_s2
                ? fmt::format("[{:.2f}, {:.2f}, {:.2f}]",
                              plane::core::normalize_log_zero((*value->accel_feedforward_m_s2)[0], 2),
                              plane::core::normalize_log_zero((*value->accel_feedforward_m_s2)[1], 2),
                              plane::core::normalize_log_zero((*value->accel_feedforward_m_s2)[2], 2))
                : "nullopt";
        return fmt::format(
            "VelocityCommand{{vn_m_s={:.2f} ve_m_s={:.2f} vd_m_s={:.2f} accel_feedforward_m_s2={} yaw={}}}",
            plane::core::normalize_log_zero(value->vn_m_s, 2),
            plane::core::normalize_log_zero(value->ve_m_s, 2),
            plane::core::normalize_log_zero(value->vd_m_s, 2), accel_text, yaw_command_text(value->yaw));
    }
    if (const auto* value = std::get_if<plane::common::AttitudeCommand>(&command.value)) {
        return fmt::format(
            "AttitudeCommand{{quat_body_to_ned=[{:.4f}, {:.4f}, {:.4f}, {:.4f}] thrust_normalized={:.3f}}}",
            plane::core::normalize_log_zero(value->quat_body_to_ned[0], 4),
            plane::core::normalize_log_zero(value->quat_body_to_ned[1], 4),
            plane::core::normalize_log_zero(value->quat_body_to_ned[2], 4),
            plane::core::normalize_log_zero(value->quat_body_to_ned[3], 4),
            plane::core::normalize_log_zero(value->thrust_normalized, 3));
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

std::optional<std::array<double, 4>> body_to_ned_quaternion(const plane::common::VehicleState& state) {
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

std::string gimbal_state_text(const plane::common::TwoAxisGimbalState& state) {
    return fmt::format(
        "{{az_rad={:.2f} el_rad={:.2f} az_rate_rad_s={:.2f} el_rate_rad_s={:.2f} timestamp_ms={} valid={}}}",
        plane::core::normalize_log_zero(state.az_rad, 2), plane::core::normalize_log_zero(state.el_rad, 2),
        plane::core::normalize_log_zero(state.az_rate_rad_s, 2),
        plane::core::normalize_log_zero(state.el_rate_rad_s, 2), state.timestamp_ms, state.valid);
}

std::string gimbal_output_text(const plane::common::TwoAxisGimbalCommand& output) {
    return fmt::format("{{mode={} az_rad={:.2f} el_rad={:.2f}}}", magic_enum::enum_name(output.mode),
                       plane::core::normalize_log_zero(output.az_rad, 2),
                       plane::core::normalize_log_zero(output.el_rad, 2));
}

std::string output_text(const plane::algorithm::MidcourseOutput& output) {
    return fmt::format(
        "{{command={{mode={} value={}}} eta_seconds={:.2f} following={} terminal_confirmed={} handover_ready={}}}",
        magic_enum::enum_name(output.command.mode), command_text(output.command),
        plane::core::normalize_log_zero(output.eta_seconds, 2), output.following, output.terminal_confirmed,
        output.handover_ready);
}

template <typename Enum>
std::string enum_name_or(Enum value, const char* fallback) {
    const auto name = magic_enum::enum_name(value);
    return name.empty() ? std::string(fallback) : std::string(name);
}

plane::common::MidcourseState to_midcourse_state(const plane::algorithm::MidcourseTelemetry& raw,
                                                 const std::string& task_id) {
    plane::common::MidcourseState state;
    state.taskId = task_id;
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
            plane::common::TrajectoryPoint{src.t_s, {src.pos_ned_m[0], src.pos_ned_m[1], src.pos_ned_m[2]}});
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
        std::optional<plane::common::TwoAxisGimbalControlMode> last_gimbal_mode;
        std::optional<std::int64_t> last_handover_wait_log_ms;
        std::optional<std::int64_t> last_telemetry_warn_ms;
        bool handover_disabled_logged = false;
        bool gimbal_paused_for_tracking = false;
    };

    Impl(plane::core::EventBus& event_bus_value, const plane::core::AppConfig& config_value,
         plane::flight_control::FlightControlApi& flight_control_value, plane::state::StateStoreApi& state_store_value,
         plane::target::TargetStoreApi& target_store_value, plane::camera::CameraControlApi& camera_control_value,
         E2eHandoverHooks e2e_hooks_value, OnboardTerminalHooks terminal_hooks_value)
        : event_bus(event_bus_value),
          config(config_value),
          flight_control(flight_control_value),
          state_store(state_store_value),
          target_store(target_store_value),
          camera_control(camera_control_value),
          e2e_hooks(std::move(e2e_hooks_value)),
          terminal_hooks(std::move(terminal_hooks_value)) {}

    bool uses_e2e_terminal() const {
        return config.anti_uav_guidance_mode == plane::core::AntiUavGuidanceMode::MidcourseE2e;
    }

    bool uses_onboard_terminal() const {
        return config.anti_uav_guidance_mode == plane::core::AntiUavGuidanceMode::MidcourseOnboardTerminal;
    }

    void sync_target_filter(bool accepting, const std::string& track_id, std::int64_t last_ts_ms,
                            bool clear_queue = false) {
        std::lock_guard<std::mutex> lock(target_mutex);
        target_accepting = accepting;
        target_track_id = track_id;
        target_last_ts_ms = last_ts_ms;
        if (clear_queue) {
            pending_targets.clear();
        }
    }

    void set_latest_state(std::optional<plane::common::MidcourseState> value) {
        std::lock_guard<std::mutex> lock(telemetry_mutex);
        latest_state = std::move(value);
    }

    static bool valid_geo_point(const plane::common::GeoPoint& point) {
        return std::isfinite(point.latitude) && std::isfinite(point.longitude) && std::isfinite(point.height) &&
               std::isfinite(point.altitude) && point.latitude >= -90.0 && point.latitude <= 90.0 &&
               point.longitude >= -180.0 && point.longitude <= 180.0;
    }

    void on_target(const plane::common::GcsTarget& target) {
        std::lock_guard<std::mutex> lock(target_mutex);
        if (!target_accepting || target_track_id.empty() || target.trackId != target_track_id ||
            target.timestamp_ms <= target_last_ts_ms) {
            return;
        }
        constexpr std::size_t kMaxPendingTargets = 256;
        if (pending_targets.size() >= kMaxPendingTargets) {
            pending_targets.erase(pending_targets.begin());
        }
        pending_targets.push_back(target);
    }

    bool flush_pending_targets_locked(std::string& error) {
        std::vector<plane::common::GcsTarget> batch;
        {
            std::lock_guard<std::mutex> lock(target_mutex);
            batch.swap(pending_targets);
        }
        std::sort(batch.begin(), batch.end(),
                  [](const auto& first, const auto& second) { return first.timestamp_ms < second.timestamp_ms; });
        for (const auto& target : batch) {
            if (target.timestamp_ms <= last_measurement_timestamp_ms) continue;
            const plane::common::TargetMeasurement measurement{target.geoPos, target.timestamp_ms};
            SPDLOG_INFO("中制导算法 MidcourseAlgorithm::updateTarget 输入: measurement={}",
                        measurement_text(measurement));
            error.clear();
            const bool updated = session->algorithm.updateTarget(measurement, error);
            SPDLOG_INFO("中制导算法 MidcourseAlgorithm::updateTarget 输出: 返回值={} error={}", updated, error);
            if (!updated) {
                error = "中制导 updateTarget 失败: " + error;
                sync_target_filter(false, {}, 0, /*clear_queue=*/true);
                return false;
            }
            last_measurement_timestamp_ms = target.timestamp_ms;
            sync_target_filter(true, locked_track_id, last_measurement_timestamp_ms);
            if (!target_update_logged) {
                target_update_logged = true;
                SPDLOG_INFO("中制导算法首次增量量测更新: trackId={} timestamp_ms={}", target.trackId,
                            target.timestamp_ms);
            }
        }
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
        std::vector<std::string> session_tracks;
        session_tracks.reserve(targets.size());
        for (const auto& target : targets) {
            if (!target_store.gcs_target_updates_after(target.trackId, target_revision).history.empty()) {
                session_tracks.push_back(target.trackId);
            }
        }
        if (session_tracks.size() > 1) {
            error = "targetTrackId 为空且当前靶机目标数不为 1";
            return false;
        }
        if (session_tracks.size() == 1) {
            locked_track_id = session_tracks.front();
            target_store.lock_required_gcs_target(locked_track_id);
            SPDLOG_INFO("中制导自动锁定唯一靶机目标: trackId={}", locked_track_id);
            return true;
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
        if (!seeker_type) {
            const auto resolved_seeker = plane::core::seeker_type_for_pod_model(config.pod_model);
            if (resolved_seeker == plane::common::SeekerType::Unknown) {
                error = "无法根据 pod_model 设置中制导导引头类型: pod_model=" +
                        (config.pod_model.empty() ? std::string("<空>") : config.pod_model);
                return false;
            }
            if (config.midcourse_config_file.empty()) {
                error = "缺少中制导算法配置文件路径 midcourse.algorithm_config_file";
                return false;
            }
            if (resolved_seeker == plane::common::SeekerType::TwoAxisGimbal &&
                config.seeker_config_file.empty()) {
                error = "缺少 pod_model 对应的两轴导引头配置文件路径: pod_model=" + config.pod_model;
                return false;
            }
            seeker_type = resolved_seeker;
        }
        if (!seeker_initialized) {
            if (*seeker_type == plane::common::SeekerType::TwoAxisGimbal) {
                SPDLOG_INFO("中制导算法 MidcourseAlgorithm::initSeekerFromIni 输入: ini_path={} seeker_type={}",
                            config.seeker_config_file, magic_enum::enum_name(*seeker_type));
                error.clear();
                const bool seeker_ok =
                    session->algorithm.initSeekerFromIni(config.seeker_config_file, *seeker_type, error);
                SPDLOG_INFO("中制导算法 MidcourseAlgorithm::initSeekerFromIni 输出: 返回值={} error={}", seeker_ok,
                            error);
                if (!seeker_ok) {
                    error = "中制导 initSeekerFromIni 失败: " + error;
                    return false;
                }
            }
            seeker_initialized = true;
        }
        const bool resolved = resolve_track_locked(error);
        if (!error.empty() || !check_target_timeout_locked(error) || !resolved) {
            return false;
        }
        if (uses_e2e_terminal() && !e2e_prewarm_started) {
            if (!e2e_hooks.begin_prewarm || !e2e_hooks.poll_healthy || !e2e_hooks.prewarm_ready) {
                error = "MidcourseE2e 模式缺少 E2E 后台预热回调";
                return false;
            }
            if (!e2e_hooks.begin_prewarm(locked_track_id, target_revision, error)) {
                return false;
            }
            e2e_prewarm_started = true;
        }
        if (uses_onboard_terminal() && !onboard_terminal_standby_started) {
            if (!terminal_hooks.begin_standby || !terminal_hooks.poll_healthy || !terminal_hooks.latest_status) {
                error = "MidcourseOnboardTerminal 模式缺少机载末制导后台监测回调";
                return false;
            }
            if (!terminal_hooks.begin_standby(error)) {
                return false;
            }
            onboard_terminal_standby_started = true;
        }
        if (initialized) {
            return true;
        }
        const std::vector<plane::common::GcsTarget> history =
            target_store.gcs_target_updates_after(locked_track_id, target_revision).history;
        const auto required_history_size = static_cast<std::size_t>(config.midcourse_target_history_size);
        if (history.size() < required_history_size) {
            return false;
        }
        if (!uses_e2e_terminal() && !uses_onboard_terminal()) {
            const auto terminal_status = flight_control.terminal_guidance_status();
            const auto terminal_status_now = std::chrono::steady_clock::now();
            const bool terminal_status_valid =
                terminal_status && terminal_status->received_at != std::chrono::steady_clock::time_point{} &&
                terminal_status->received_at <= terminal_status_now &&
                terminal_status_now - terminal_status->received_at <=
                    std::chrono::milliseconds(config.px4_terminal_status_validity_ms);
            if (!terminal_status_valid ||
                terminal_status->state != plane::flight_control::TerminalGuidanceState::NotStarted) {
                SPDLOG_WARN("中制导启动时飞控末制导状态异常，继续启动 Offboard: 状态在有效期内={} ready={} state={}",
                            terminal_status_valid, terminal_status ? terminal_status->ready : false,
                            terminal_status ? magic_enum::enum_name(terminal_status->state) : "<无>");
            }
        }
        const auto first = history.end() - static_cast<std::ptrdiff_t>(required_history_size);
        std::vector<plane::common::GcsTarget> init_history(first, history.end());
        for (std::size_t index = 1; index < init_history.size(); ++index) {
            if (init_history[index].timestamp_ms <= init_history[index - 1].timestamp_ms) {
                error = "中制导初始化历史时间戳未严格递增";
                return false;
            }
        }
        std::vector<plane::common::TargetMeasurement> measurements;
        measurements.reserve(init_history.size());
        for (const auto& target : init_history) {
            measurements.push_back({target.geoPos, target.timestamp_ms});
        }
        const plane::common::VehicleState own = state_store.own_state();
        if (!valid_geo_point(own.startPos)) {
            error = "中制导初始化参考原点 startPos 非法";
            return false;
        }
        if (!check_target_timeout_locked(error)) {
            return false;
        }
        const double update_dt_s = config.bt_tick_period_s();
        SPDLOG_INFO(
            "中制导算法 MidcourseAlgorithm::initFromIni 输入: history={} ned_ref={} ini_path={} "
            "update_dt_s={} trackId={} seeker_type={}",
            history_text(measurements), geo_text(own.startPos), config.midcourse_config_file, update_dt_s,
            locked_track_id, magic_enum::enum_name(*seeker_type));
        error.clear();
        const bool initialized_algorithm =
            session->algorithm.initFromIni(measurements, own.startPos, config.midcourse_config_file, update_dt_s, error);
        SPDLOG_INFO("中制导算法 MidcourseAlgorithm::initFromIni 输出: 返回值={} error={}", initialized_algorithm, error);
        if (!initialized_algorithm) {
            error = "中制导 initFromIni 失败: " + error;
            return false;
        }
        last_measurement_timestamp_ms = init_history.back().timestamp_ms;
        sync_target_filter(true, locked_track_id, last_measurement_timestamp_ms);
        initialized = true;
        if (*seeker_type == plane::common::SeekerType::TwoAxisGimbal) {
            camera_control.begin_task_gimbal_control();
            task_gimbal_control_started = true;
        }
        SPDLOG_INFO("中制导初始化完成: trackId={} history_size={} update_dt_s={:.3f}", locked_track_id,
                    init_history.size(), update_dt_s);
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

    void update_gimbal_locked(const plane::common::EgoState& vehicle, std::int64_t now) {
        if (seeker_type != plane::common::SeekerType::TwoAxisGimbal ||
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
        plane::common::TwoAxisGimbalState state;
        if (const auto raw = camera_control.gimbal_state()) {
            if (std::isfinite(raw->yaw_deg) && std::isfinite(raw->pitch_deg) &&
                std::isfinite(raw->yaw_rate_deg_s) && std::isfinite(raw->pitch_rate_deg_s)) {
                state.az_rad = raw->yaw_deg * kDegToRad;
                state.el_rad = raw->pitch_deg * kDegToRad;
                state.az_rate_rad_s = raw->yaw_rate_deg_s * kDegToRad;
                state.el_rate_rad_s = raw->pitch_rate_deg_s * kDegToRad;
                state.timestamp_ms = raw->timestamp_ms;
                state.valid = true;
            }
        }

        plane::common::TwoAxisGimbalCommand output;
        std::string gimbal_error;
        const bool updated = session->algorithm.updateGimbal(vehicle, state, output, gimbal_error);
        const bool known_mode = output.mode == plane::common::TwoAxisGimbalControlMode::Hold ||
                                output.mode == plane::common::TwoAxisGimbalControlMode::AngleTrack;
        const bool valid_angles = output.mode != plane::common::TwoAxisGimbalControlMode::AngleTrack ||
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
                "中制导算法 MidcourseAlgorithm::updateGimbal 输入: vehicle={{geo_pos={} ned_origin={} "
                "vn_m_s={:.2f} ve_m_s={:.2f} vd_m_s={:.2f} yaw_rad={:.2f} quat_body_to_ned={}}} "
                "gimbal_state={}",
                geo_text(vehicle.geo_pos), geo_text(vehicle.ned_origin),
                plane::core::normalize_log_zero(vehicle.vn_m_s, 2),
                plane::core::normalize_log_zero(vehicle.ve_m_s, 2),
                plane::core::normalize_log_zero(vehicle.vd_m_s, 2),
                plane::core::normalize_log_zero(vehicle.yaw_rad.value_or(0.0), 2),
                quaternion_text(vehicle.quat_body_to_ned), gimbal_state_text(state));
            if (output.mode == plane::common::TwoAxisGimbalControlMode::AngleTrack) {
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
                "中制导算法 MidcourseAlgorithm::updateGimbal 输入: vehicle={{geo_pos={} ned_origin={} "
                "vn_m_s={:.2f} ve_m_s={:.2f} vd_m_s={:.2f} yaw_rad={:.2f} quat_body_to_ned={}}} "
                "gimbal_state={}",
                geo_text(vehicle.geo_pos), geo_text(vehicle.ned_origin),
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
        if (!valid_output || output.mode == plane::common::TwoAxisGimbalControlMode::Hold) {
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
            set_latest_state(to_midcourse_state(telemetry, task_id));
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
    E2eHandoverHooks e2e_hooks;
    OnboardTerminalHooks terminal_hooks;
    mutable std::mutex mutex;
    mutable std::mutex target_mutex;
    mutable std::mutex telemetry_mutex;
    bool initialized = false;
    bool e2e_prewarm_started = false;
    bool handed_over_to_e2e = false;
    bool onboard_terminal_standby_started = false;
    bool handed_over_to_onboard_terminal = false;
    bool target_update_logged = false;
    bool task_auto_lock_requested = false;
    bool task_gimbal_control_started = false;
    bool task_gimbal_manual_override = false;
    plane::core::MidcourseHandoverSignal active_handover_signal =
        plane::core::MidcourseHandoverSignal::HandoverReady;
    int attack_attempt = 1;
    std::string task_id;
    std::string requested_track_id;
    std::string locked_track_id;
    std::int64_t start_ms = 0;
    std::uint64_t target_revision = 0;
    std::int64_t last_progress_log_ms = 0;
    std::int64_t last_measurement_timestamp_ms = 0;
    bool target_accepting = false;
    std::string target_track_id;
    std::int64_t target_last_ts_ms = 0;
    std::vector<plane::common::GcsTarget> pending_targets;
    std::optional<plane::common::SeekerType> seeker_type;
    bool seeker_initialized = false;
    std::optional<AlgorithmSession> session;
    std::optional<plane::common::MidcourseState> latest_state;
    plane::core::EventBus::ScopedSubscription target_sub;
};

MidcourseController::MidcourseController(plane::core::EventBus& event_bus, const plane::core::AppConfig& config,
                                         plane::flight_control::FlightControlApi& flight_control,
                                         plane::state::StateStoreApi& state_store,
                                         plane::target::TargetStoreApi& target_store,
                                         plane::camera::CameraControlApi& camera_control, E2eHandoverHooks e2e_hooks,
                                         OnboardTerminalHooks terminal_hooks)
    : impl_(std::make_unique<Impl>(event_bus, config, flight_control, state_store, target_store, camera_control,
                                   std::move(e2e_hooks), std::move(terminal_hooks))) {}

MidcourseController::~MidcourseController() { shutdown(); }

void MidcourseController::start() {
    if (!impl_ || impl_->target_sub) {
        return;
    }
    impl_->target_sub = impl_->event_bus.subscribe_scoped<plane::common::GcsTarget>(
        plane::communication::events::kGcsTargetReceived,
        [impl = impl_.get()](const plane::common::GcsTarget& target) { impl->on_target(target); });
}

void MidcourseController::shutdown() {
    if (!impl_) {
        return;
    }
    impl_->target_sub.reset();
    stop();
}

bool MidcourseController::begin(const std::string& requested_track_id, std::uint64_t target_history_start_revision,
                                std::string& error,
                                std::optional<plane::core::MidcourseHandoverSignal> handover_signal_override,
                                int attack_attempt, const std::string& task_id) {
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
    impl_->e2e_prewarm_started = false;
    impl_->handed_over_to_e2e = false;
    impl_->onboard_terminal_standby_started = false;
    impl_->handed_over_to_onboard_terminal = false;
    impl_->target_update_logged = false;
    impl_->task_auto_lock_requested = false;
    impl_->task_gimbal_manual_override = false;
    impl_->active_handover_signal = handover_signal_override.value_or(impl_->config.midcourse_handover_signal);
    impl_->attack_attempt = attack_attempt;
    impl_->task_id = task_id;
    impl_->requested_track_id = requested_track_id;
    impl_->locked_track_id.clear();
    impl_->target_revision = target_history_start_revision;
    impl_->start_ms = plane::core::now_ms();
    impl_->last_progress_log_ms = impl_->start_ms - kProgressLogIntervalMs;
    impl_->last_measurement_timestamp_ms = 0;
    impl_->sync_target_filter(false, {}, 0, /*clear_queue=*/true);
    impl_->seeker_type.reset();
    impl_->seeker_initialized = false;
    impl_->set_latest_state(std::nullopt);
    impl_->session.emplace();
    SPDLOG_INFO(
        "中制导会话启动: taskId={} requested_track_id={} target_history_start_revision={} target_history_size={} "
        "target_timeout_ms={} handover_signal={} attack_attempt={}",
        impl_->task_id.empty() ? "<无>" : impl_->task_id, requested_track_id.empty() ? "<自动>" : requested_track_id,
        impl_->target_revision, impl_->config.midcourse_target_history_size, impl_->config.midcourse_target_timeout_ms,
        plane::core::midcourse_handover_signal_name(impl_->active_handover_signal), impl_->attack_attempt);
    return true;
}

MidcourseController::TickResult MidcourseController::tick(std::string& error) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->session) {
        error = "中制导会话未启动";
        return TickResult::Failure;
    }
    if (impl_->uses_e2e_terminal() && impl_->e2e_prewarm_started && impl_->e2e_hooks.poll_healthy) {
        std::string prewarm_error;
        if (!impl_->e2e_hooks.poll_healthy(prewarm_error)) {
            impl_->set_latest_state(std::nullopt);
            error = prewarm_error.empty() ? "E2E 后台预热会话异常失败" : prewarm_error;
            return TickResult::Failure;
        }
    }
    if (impl_->uses_onboard_terminal() && impl_->onboard_terminal_standby_started &&
        impl_->terminal_hooks.poll_healthy) {
        std::string terminal_error;
        if (!impl_->terminal_hooks.poll_healthy(terminal_error)) {
            impl_->set_latest_state(std::nullopt);
            error = terminal_error.empty() ? "机载末制导后台监测会话异常失败" : terminal_error;
            return TickResult::Failure;
        }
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

    const plane::common::VehicleState own = impl_->state_store.own_state();
    if (!std::isfinite(static_cast<double>(own.yaw_deg))) {
        impl_->set_latest_state(std::nullopt);
        error = "中制导本机实际航向 yaw_deg 必须为有限数";
        return TickResult::Failure;
    }
    if (!Impl::valid_geo_point(own.geoPos) || !Impl::valid_geo_point(own.startPos) ||
        !std::isfinite(static_cast<double>(own.vn_m_s)) || !std::isfinite(static_cast<double>(own.ve_m_s)) ||
        !std::isfinite(static_cast<double>(own.vd_m_s))) {
        impl_->set_latest_state(std::nullopt);
        error = "中制导本机遥测位置或速度必须为有限数";
        return TickResult::Failure;
    }
    const bool uses_two_axis_gimbal =
        impl_->seeker_type == plane::common::SeekerType::TwoAxisGimbal;
    const plane::common::EgoState vehicle{
        own.geoPos, own.startPos, own.vn_m_s, own.ve_m_s, own.vd_m_s,
        static_cast<double>(own.yaw_deg) * kDegToRad,
        uses_two_axis_gimbal ? body_to_ned_quaternion(own) : std::nullopt, std::nullopt};
    if (!impl_->check_target_timeout_locked(error)) {
        impl_->set_latest_state(std::nullopt);
        return TickResult::Failure;
    }
    plane::algorithm::MidcourseOutput output;
    error.clear();
    const bool updated = impl_->session->algorithm.update(vehicle, output, error);
    const std::int64_t now = plane::core::now_ms();
    auto& last_update_log_ms = impl_->session->last_update_log_ms;
    const auto handover_signal = impl_->active_handover_signal;
    const auto handover_signal_name = plane::core::midcourse_handover_signal_name(handover_signal);
    const bool midcourse_ready = handover_signal == plane::core::MidcourseHandoverSignal::Following
                                     ? output.following
                                     : output.handover_ready;
    const bool first_midcourse_ready = updated && midcourse_ready && !impl_->task_auto_lock_requested;
    if (!updated || !last_update_log_ms || now - *last_update_log_ms >= kUpdateLogIntervalMs ||
        first_midcourse_ready) {
        SPDLOG_INFO(
            "中制导算法 MidcourseAlgorithm::update 输入: "
            "vehicle={{geo_pos={} ned_origin={} vn_m_s={:.2f} ve_m_s={:.2f} vd_m_s={:.2f} yaw_rad={:.2f} "
            "quat_body_to_ned={}}}",
            geo_text(vehicle.geo_pos), geo_text(vehicle.ned_origin),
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
        impl_->set_latest_state(std::nullopt);
        error = "中制导 update 失败: " + error;
        return TickResult::Failure;
    }
    if (first_midcourse_ready) {
        impl_->camera_control.set_task_auto_lock_enabled(true);
        impl_->task_auto_lock_requested = true;
        SPDLOG_INFO("中制导已请求导引头自动锁定");
    }
    if (!impl_->check_target_timeout_locked(error)) {
        impl_->set_latest_state(std::nullopt);
        return TickResult::Failure;
    }
    const auto* velocity = std::get_if<plane::common::VelocityCommand>(&output.command.value);
    const auto* attitude = std::get_if<plane::common::AttitudeCommand>(&output.command.value);
    bool sent = false;
    if (output.command.mode == plane::common::ControlMode::Velocity && velocity) {
        plane::common::NedVelocity command;
        command.north_m_s = velocity->vn_m_s;
        command.east_m_s = velocity->ve_m_s;
        command.down_m_s = velocity->vd_m_s;
        if (velocity->yaw.mode == plane::common::YawMode::Angle) {
            command.yaw_deg = velocity->yaw.yaw_rad * kRadToDeg;
        } else if (velocity->yaw.mode == plane::common::YawMode::None) {
            command.yaw_deg = static_cast<double>(own.yaw_deg);
        } else {
            impl_->set_latest_state(std::nullopt);
            error = "中制导速度控制不支持角速度航向约束模式";
            return TickResult::Failure;
        }
        sent = impl_->flight_control.set_ned_velocity(command, error);
    } else if (output.command.mode == plane::common::ControlMode::Attitude && attitude) {
        sent = impl_->flight_control.set_attitude(*attitude, error);
    } else {
        impl_->set_latest_state(std::nullopt);
        error = "中制导算法输出模式与指令类型不一致";
        return TickResult::Failure;
    }
    if (!sent) {
        impl_->set_latest_state(std::nullopt);
        error = "中制导飞控指令执行失败: " + error;
        return TickResult::Failure;
    }
    if (first_midcourse_ready) {
        SPDLOG_INFO("导引头自动锁定触发拍中制导设定值已下发");
    }
    impl_->refresh_telemetry_locked(now);
    if (midcourse_ready) {
        if (impl_->uses_e2e_terminal()) {
            const bool tracking_ok = impl_->camera_control.tracking_valid();
            std::int64_t prewarm_elapsed_ms = 0;
            const bool prewarm_ok =
                impl_->e2e_hooks.prewarm_ready && impl_->e2e_hooks.prewarm_ready(&prewarm_elapsed_ms);
            const bool terminal_ready = tracking_ok && prewarm_ok;
            if (terminal_ready && impl_->config.midcourse_enter_on_handover) {
                SPDLOG_INFO(
                    "中末制导交班条件满足（E2E 末端）: {}=true tracking_valid=true e2e_prewarm_ready=true "
                    "prewarm_elapsed_ms={}",
                    handover_signal_name, prewarm_elapsed_ms);
                impl_->end_task_gimbal_control_locked();
                impl_->set_latest_state(std::nullopt);
                impl_->handed_over_to_e2e = true;
                if (impl_->e2e_hooks.handoff_auto_lock) {
                    impl_->e2e_hooks.handoff_auto_lock(impl_->task_auto_lock_requested);
                }
                return TickResult::Handover;
            }
            if (!terminal_ready) {
                impl_->session->handover_disabled_logged = false;
                auto& last_log_ms = impl_->session->last_handover_wait_log_ms;
                if (!last_log_ms || now - *last_log_ms >= kUpdateLogIntervalMs) {
                    SPDLOG_INFO(
                        "中制导已允许交班，等待机载 E2E 末制导条件: tracking_valid={} e2e_prewarm_ready={} "
                        "prewarm_elapsed_ms={}/{}",
                        tracking_ok, prewarm_ok, prewarm_elapsed_ms, impl_->config.e2e_warmup_duration_ms);
                    last_log_ms = now;
                }
            } else if (!impl_->session->handover_disabled_logged) {
                SPDLOG_INFO(
                    "中末制导交班条件已满足（E2E 末端），但 midcourse.enter_on_handover=false，中制导将持续运行");
                impl_->session->handover_disabled_logged = true;
            }
        } else if (impl_->uses_onboard_terminal()) {
            const auto status = impl_->terminal_hooks.latest_status ? impl_->terminal_hooks.latest_status()
                                                                    : plane::algorithm::TerminalStatus{};
            const bool terminal_ready =
                status.state == plane::algorithm::TerminalState::NotStarted && status.ready;
            if (terminal_ready && impl_->config.midcourse_enter_on_handover) {
                SPDLOG_INFO("中末制导交班条件满足（机载末制导）: {}=true ready=true state=NotStarted",
                            handover_signal_name);
                impl_->end_task_gimbal_control_locked();
                impl_->set_latest_state(std::nullopt);
                impl_->handed_over_to_onboard_terminal = true;
                return TickResult::Handover;
            }
            if (!terminal_ready) {
                impl_->session->handover_disabled_logged = false;
                auto& last_log_ms = impl_->session->last_handover_wait_log_ms;
                if (!last_log_ms || now - *last_log_ms >= kUpdateLogIntervalMs) {
                    SPDLOG_INFO(
                        "中制导已允许交班，等待机载末制导条件: ready={} state={} tracking_valid={}",
                        status.ready, magic_enum::enum_name(status.state), impl_->camera_control.tracking_valid());
                    last_log_ms = now;
                }
            } else if (!impl_->session->handover_disabled_logged) {
                SPDLOG_INFO(
                    "中末制导交班条件已满足（机载末制导），但 midcourse.enter_on_handover=false，中制导将持续运行");
                impl_->session->handover_disabled_logged = true;
            }
        } else {
            const auto status = impl_->flight_control.terminal_guidance_status();
            const auto received_now = std::chrono::steady_clock::now();
            const bool status_in_effect = status &&
                                          status->received_at != std::chrono::steady_clock::time_point{} &&
                                          status->received_at <= received_now &&
                                          received_now - status->received_at <=
                                              std::chrono::milliseconds(impl_->config.px4_terminal_status_validity_ms);
            const bool terminal_ready = status_in_effect && status->ready &&
                                        status->state == plane::flight_control::TerminalGuidanceState::NotStarted;
            if (terminal_ready && impl_->config.midcourse_enter_on_handover) {
                SPDLOG_INFO("中末制导交班条件满足: {}=true ready=true state=NotStarted", handover_signal_name);
                impl_->end_task_gimbal_control_locked();
                impl_->set_latest_state(std::nullopt);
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
                    "中末制导交班条件已满足，但 midcourse.enter_on_handover=false，中制导将持续运行");
                impl_->session->handover_disabled_logged = true;
            }
        }
    } else {
        impl_->session->handover_disabled_logged = false;
    }
    impl_->update_gimbal_locked(vehicle, now);
    if (!impl_->flush_pending_targets_locked(error)) {
        impl_->set_latest_state(std::nullopt);
        return TickResult::Failure;
    }
    return TickResult::Running;
}

void MidcourseController::stop() {
    if (!impl_) {
        return;
    }
    std::function<void()> stop_prewarm_cb;
    std::function<void()> stop_terminal_cb;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->end_task_gimbal_control_locked();
        if (impl_->e2e_prewarm_started && !impl_->handed_over_to_e2e && impl_->e2e_hooks.stop_prewarm) {
            stop_prewarm_cb = impl_->e2e_hooks.stop_prewarm;
        }
        if (impl_->onboard_terminal_standby_started && !impl_->handed_over_to_onboard_terminal &&
            impl_->terminal_hooks.stop_standby) {
            stop_terminal_cb = impl_->terminal_hooks.stop_standby;
        }
        impl_->initialized = false;
        impl_->e2e_prewarm_started = false;
        impl_->handed_over_to_e2e = false;
        impl_->onboard_terminal_standby_started = false;
        impl_->handed_over_to_onboard_terminal = false;
        impl_->target_update_logged = false;
        impl_->task_id.clear();
        impl_->requested_track_id.clear();
        impl_->locked_track_id.clear();
        impl_->last_measurement_timestamp_ms = 0;
        impl_->sync_target_filter(false, {}, 0, /*clear_queue=*/true);
        impl_->seeker_type.reset();
        impl_->seeker_initialized = false;
        impl_->set_latest_state(std::nullopt);
        impl_->task_gimbal_manual_override = false;
        impl_->session.reset();
    }
    if (stop_prewarm_cb) {
        stop_prewarm_cb();
    }
    if (stop_terminal_cb) {
        stop_terminal_cb();
    }
}

std::optional<plane::common::MidcourseState> MidcourseController::latest_state() const {
    if (!impl_) {
        return std::nullopt;
    }
    std::lock_guard<std::mutex> lock(impl_->telemetry_mutex);
    return impl_->latest_state;
}

}  // namespace plane::task

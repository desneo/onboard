#include "task/nodes/e2e_controller.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <magic_enum/magic_enum.hpp>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "algorithm/e2e_alg.h"
#include "core/log_value.h"
#include "core/time_utils.h"
#include "geo/geo_tool.h"

namespace plane::task {
namespace {

using Clock = std::chrono::steady_clock;

constexpr auto kControlPeriod = std::chrono::microseconds(16667);  // 60 Hz
constexpr double kNominalDtS = 1.0 / 60.0;
constexpr double kMinStepDtS = 0.002;
constexpr double kMaxStepDtS = 0.20;
constexpr std::int64_t kSummaryLogIntervalMs = 1000;
constexpr std::int64_t kWarmupGimbalRefreshMs = 100;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

double monotonic_seconds(Clock::time_point point) {
    return std::chrono::duration<double>(point.time_since_epoch()).count();
}

std::array<double, 4> euler_deg_to_quat_frd_to_ned(double roll_deg, double pitch_deg, double yaw_deg) {
    const double roll = roll_deg * kDegToRad;
    const double pitch = pitch_deg * kDegToRad;
    const double yaw = yaw_deg * kDegToRad;
    const double cr = std::cos(roll * 0.5);
    const double sr = std::sin(roll * 0.5);
    const double cp = std::cos(pitch * 0.5);
    const double sp = std::sin(pitch * 0.5);
    const double cy = std::cos(yaw * 0.5);
    const double sy = std::sin(yaw * 0.5);
    return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
}

std::string trim_ini_ws(const std::string& input) {
    std::size_t begin = 0;
    while (begin < input.size() && std::isspace(static_cast<unsigned char>(input[begin]))) {
        ++begin;
    }
    std::size_t end = input.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(input[end - 1]))) {
        --end;
    }
    return input.substr(begin, end - begin);
}

std::string strip_ini_inline_comment(const std::string& input) {
    for (std::size_t i = 0; i < input.size(); ++i) {
        if (input[i] == '#' || input[i] == ';') {
            return input.substr(0, i);
        }
    }
    return input;
}

/// 从 E2E 装配 INI 指定节中提取字段值。
std::optional<std::string> extract_ini_section_field(const std::string& ini_path, const std::string& target_section,
                                                     const std::string& field_name, std::string& error) {
    std::ifstream file(ini_path);
    if (!file.is_open()) {
        error = "无法打开 E2E 配置文件: path=" + ini_path;
        return std::nullopt;
    }
    std::string section;
    std::string line;
    int line_no = 0;
    while (std::getline(file, line)) {
        ++line_no;
        if (line_no == 1 && line.size() >= 3 && static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB && static_cast<unsigned char>(line[2]) == 0xBF) {
            line.erase(0, 3);
        }
        line = trim_ini_ws(line);
        if (line.empty() || line[0] == '#' || line[0] == ';') {
            continue;
        }
        if (line[0] == '[') {
            const std::size_t close = line.find(']');
            if (close == std::string::npos) {
                continue;
            }
            section = trim_ini_ws(line.substr(1, close - 1));
            continue;
        }
        if (section != target_section) {
            continue;
        }
        const std::size_t eq = line.find('=');
        if (eq == std::string::npos) {
            continue;
        }
        const std::string key = trim_ini_ws(line.substr(0, eq));
        if (key == field_name) {
            return trim_ini_ws(strip_ini_inline_comment(line.substr(eq + 1)));
        }
    }
    return std::nullopt;
}

bool validate_e2e_seeker_match(const std::string& config_ini_path, const std::string& pod_model, std::string& error) {
    const auto seeker_spec = extract_ini_section_field(config_ini_path, "e2e", "seeker", error);
    if (!error.empty()) {
        return false;
    }
    if (!seeker_spec || seeker_spec->empty()) {
        return true;
    }
    const std::string& spec = *seeker_spec;
    const auto ends_with = [](const std::string& value, const std::string& suffix) {
        return value.size() >= suffix.size() &&
               value.compare(value.size() - suffix.size(), suffix.size(), suffix) == 0;
    };
    if (spec == "gazebo_two_axis.ini" || ends_with(spec, "/gazebo_two_axis.ini")) {
        SPDLOG_WARN("E2E 配置使用自定义仿真导引头模板: config_file={} seeker={} pod_model={}", config_ini_path, spec,
                    pod_model);
        return true;
    }
    std::string resolved_model = spec;
    if (ends_with(spec, ".ini") || spec.find('/') != std::string::npos) {
        resolved_model = std::filesystem::path(spec).stem().string();
    }
    if (resolved_model != pod_model) {
        error = "E2E 配置文件导引头型号与本机部署预置不一致: seeker=" + spec + " pod_model=" + pod_model;
        return false;
    }
    return true;
}

bool valid_geo_point(const plane::common::GeoPoint& point) {
    return std::isfinite(point.latitude) && std::isfinite(point.longitude) && std::isfinite(point.altitude) &&
           std::abs(point.latitude) <= 90.0 && std::abs(point.longitude) <= 180.0;
}

bool build_own_state(const plane::flight_control::OwnMotionState& motion, const plane::common::GeoPoint& ned_origin,
                     plane::algorithm::E2eOwnState& out) {
    if (!motion.connected || !motion.position_valid || !valid_geo_point(motion.geoPos)) {
        return false;
    }
    if (!std::isfinite(motion.receive_time_s) || motion.receive_time_s <= 0.0) {
        return false;
    }
    if (!std::isfinite(motion.vn_m_s) || !std::isfinite(motion.ve_m_s) || !std::isfinite(motion.vd_m_s) ||
        !std::isfinite(motion.roll_deg) || !std::isfinite(motion.pitch_deg) || !std::isfinite(motion.yaw_deg)) {
        return false;
    }
    const auto ned = plane::geo::GeoCalculator::wgs84_to_ned_m(ned_origin, motion.geoPos);
    const auto quat = euler_deg_to_quat_frd_to_ned(motion.roll_deg, motion.pitch_deg, motion.yaw_deg);
    out = plane::algorithm::E2eOwnState{};
    out.frame = plane::algorithm::E2ePositionFrame::Ned;
    out.local_position_valid = true;
    out.local_position[0] = ned[0];
    out.local_position[1] = ned[1];
    out.local_position[2] = ned[2];
    out.geo_valid = true;
    out.geo = motion.geoPos;
    out.velocity_ned_m_s[0] = motion.vn_m_s;
    out.velocity_ned_m_s[1] = motion.ve_m_s;
    out.velocity_ned_m_s[2] = motion.vd_m_s;
    out.quaternion_frd_to_ned[0] = quat[0];
    out.quaternion_frd_to_ned[1] = quat[1];
    out.quaternion_frd_to_ned[2] = quat[2];
    out.quaternion_frd_to_ned[3] = quat[3];
    if (motion.body_rate_valid && std::isfinite(motion.roll_rate_rad_s) && std::isfinite(motion.pitch_rate_rad_s) &&
        std::isfinite(motion.yaw_rate_rad_s)) {
        out.body_rate_frd_rad_s[0] = motion.roll_rate_rad_s;
        out.body_rate_frd_rad_s[1] = motion.pitch_rate_rad_s;
        out.body_rate_frd_rad_s[2] = motion.yaw_rate_rad_s;
    }
    if (std::isfinite(motion.geoPos.height)) {
        out.agl_valid = true;
        out.agl_m = static_cast<double>(motion.geoPos.height);
    }
    out.receive_time_s = motion.receive_time_s;
    return true;
}

plane::algorithm::E2eGimbalState build_gimbal_state(const plane::camera::PodOpticalState& optical,
                                                    plane::common::SeekerType seeker_type, double receive_time_s) {
    plane::algorithm::E2eGimbalState state{};
    state.connected = optical.connected;
    if (!optical.connected) {
        state.track_status = plane::algorithm::E2eTrackStatus::Off;
    } else if (optical.tracking_valid) {
        state.track_status = plane::algorithm::E2eTrackStatus::Tracking;
    } else {
        state.track_status = plane::algorithm::E2eTrackStatus::Searching;
    }
    state.receive_time_s = receive_time_s;
    if (optical.frame_sequence > 0 && std::isfinite(optical.sample_monotonic_s) && optical.sample_monotonic_s > 0.0) {
        state.optical_stamp_valid = true;
        state.optical_stamp_s = optical.sample_monotonic_s;
        state.packet_sequence_valid = true;
        state.packet_sequence = optical.frame_sequence;
    }
    if (optical.tracking_valid) {
        if (std::isfinite(optical.yaw_misalignment_deg) && std::isfinite(optical.pitch_misalignment_deg)) {
            state.yaw_misalignment_rad = optical.yaw_misalignment_deg * kDegToRad;
            state.pitch_misalignment_rad = optical.pitch_misalignment_deg * kDegToRad;
        } else {
            state.track_status = plane::algorithm::E2eTrackStatus::Searching;
        }
    }
    if (seeker_type == plane::common::SeekerType::TwoAxisGimbal && optical.gimbal &&
        std::isfinite(optical.gimbal->yaw_deg) && std::isfinite(optical.gimbal->pitch_deg) &&
        std::isfinite(optical.gimbal->yaw_rate_deg_s) && std::isfinite(optical.gimbal->pitch_rate_deg_s)) {
        state.frame_yaw_rad = optical.gimbal->yaw_deg * kDegToRad;
        state.frame_pitch_rad = optical.gimbal->pitch_deg * kDegToRad;
        state.frame_rate_valid = true;
        state.frame_yaw_rate_rad_s = optical.gimbal->yaw_rate_deg_s * kDegToRad;
        state.frame_pitch_rate_rad_s = optical.gimbal->pitch_rate_deg_s * kDegToRad;
    }
    return state;
}

plane::algorithm::E2eCueMeasurement build_cue_measurement(const plane::common::GcsTarget& target,
                                                          const plane::common::GeoPoint& ned_origin,
                                                          std::uint32_t sequence, double receive_time_s) {
    const auto ned = plane::geo::GeoCalculator::wgs84_to_ned_m(ned_origin, target.geoPos);
    plane::algorithm::E2eCueMeasurement cue{};
    cue.present = true;
    cue.frame = plane::algorithm::E2ePositionFrame::Ned;
    cue.local_position_valid = true;
    cue.local_position[0] = ned[0];
    cue.local_position[1] = ned[1];
    cue.local_position[2] = ned[2];
    cue.geo_valid = true;
    cue.geo = target.geoPos;
    cue.velocity_valid = false;
    cue.sequence = sequence;
    cue.source_time_valid = target.timestamp_ms > 0;
    cue.source_time_s = static_cast<double>(target.timestamp_ms) * 1.0e-3;
    cue.receive_time_s = receive_time_s;
    return cue;
}

}  // namespace

struct E2eController::Impl {
    struct Session {
        plane::algorithm::E2eAlgorithm algorithm;
        std::mutex algorithm_mutex;
        bool listener_active = true;
        plane::common::SeekerType seeker_type = plane::common::SeekerType::Unknown;
        plane::common::GeoPoint ned_origin{};
        std::string locked_track_id;
        std::uint64_t target_revision = 0;
        std::atomic<bool> prewarm_only{false};
        std::atomic<bool> reattack_fallback_armed{false};
        std::int64_t prewarm_start_ms = 0;
        std::atomic<std::int64_t> session_start_ms{0};
        std::uint32_t cue_sequence = 0;
        std::int64_t last_cue_timestamp_ms = 0;
        std::optional<plane::common::GcsTarget> latest_target;
        std::optional<std::int64_t> last_cue_received_ms;
        std::uint32_t last_optical_sequence = 0;
        bool last_optical_connected = false;
        std::atomic<bool> auto_lock_triggered{false};
        std::mutex gimbal_mutex;
        bool task_gimbal_control_started = false;
        bool gimbal_yielded_to_tracker = false;
        std::atomic<bool> active_entered{false};
        bool ever_tracked_optically = false;
        std::atomic<std::uint64_t> step_count{0};
        std::optional<std::int64_t> last_warmup_gimbal_ms;
        std::optional<std::int64_t> last_summary_log_ms;
        std::optional<std::int64_t> last_cue_warn_ms;
        std::optional<std::int64_t> last_optical_warn_ms;
        std::optional<Clock::time_point> optical_loss_since;
        plane::algorithm::E2eSafetyState last_safety_state = plane::algorithm::E2eSafetyState::Nominal;
    };

    Impl(const plane::core::AppConfig& config_value, plane::flight_control::FlightControlApi& flight_control_value,
         plane::state::StateStoreApi& state_store_value, plane::target::TargetStoreApi& target_store_value,
         plane::camera::CameraControlApi& camera_control_value)
        : config(config_value),
          flight_control(flight_control_value),
          state_store(state_store_value),
          target_store(target_store_value),
          camera_control(camera_control_value) {}

    bool resolve_track(const std::string& requested_track_id, std::uint64_t target_revision, std::string& out_track_id,
                       std::string& error) {
        if (!requested_track_id.empty()) {
            out_track_id = requested_track_id;
            return true;
        }
        const auto targets = target_store.gcs_targets();
        std::vector<std::string> session_tracks;
        session_tracks.reserve(targets.size());
        for (const auto& target : targets) {
            if (!target_store.gcs_target_updates_after(target.trackId, target_revision).history.empty()) {
                session_tracks.push_back(target.trackId);
            }
        }
        if (session_tracks.size() > 1) {
            error = "targetTrackId 为空且本次任务有效靶机目标数不为 1";
            return false;
        }
        if (session_tracks.size() == 1) {
            out_track_id = session_tracks.front();
            target_store.lock_required_gcs_target(out_track_id);
            SPDLOG_INFO("E2E 自动锁定唯一靶机目标: trackId={}", out_track_id);
            return true;
        }
        if (targets.size() == 1) {
            out_track_id = targets.front().trackId;
            target_store.lock_required_gcs_target(out_track_id);
            SPDLOG_INFO("E2E 自动锁定唯一靶机目标: trackId={}", out_track_id);
            return true;
        }
        error = "E2E 启动失败: 缺少唯一有效靶机航迹";
        return false;
    }

    void release_task_gimbal(Session& s) {
        std::lock_guard<std::mutex> lock(s.gimbal_mutex);
        release_task_gimbal_locked(s);
    }

    void release_task_gimbal_locked(Session& s) {
        if (!s.task_gimbal_control_started) {
            return;
        }
        static_cast<void>(camera_control.set_task_gimbal_angles(std::nullopt));
        camera_control.end_task_gimbal_control();
        s.task_gimbal_control_started = false;
    }

    void notify_control_thread(bool immediate = false) {
        {
            std::lock_guard<std::mutex> lock(wakeup_mutex);
            if (immediate) {
                wake_immediate = true;
            }
        }
        wakeup_cv.notify_all();
    }

    void record_failure(std::string reason, bool retryable = false) {
        {
            std::lock_guard<std::mutex> lock(state_mutex);
            if (!failed) {
                failed = true;
                failure_reason = std::move(reason);
                failure_retryable = retryable;
            }
        }
        state_cv.notify_all();
        stop_requested.store(true, std::memory_order_release);
        notify_control_thread();
    }

    /// 迎头打击可重攻失败时，立刻以当前速度与航向切回 Offboard 速度保活，
    /// 避免后续 E2E 线程停止与黑匣子刷盘期间设定值断流导致飞控切 Hold 误触人工接管。
    bool finish_retryable_strike_failure(Session& s, const plane::flight_control::OwnMotionState& motion,
                                         std::string reason) {
        release_task_gimbal(s);
        if (!s.reattack_fallback_armed.load(std::memory_order_acquire)) {
            flight_control.clear_offboard();
            record_failure(std::move(reason), /*retryable=*/false);
            return false;
        }
        plane::common::NedVelocity hold_vel{};
        if (std::isfinite(motion.vn_m_s) && std::isfinite(motion.ve_m_s) && std::isfinite(motion.vd_m_s)) {
            hold_vel.north_m_s = motion.vn_m_s;
            hold_vel.east_m_s = motion.ve_m_s;
            hold_vel.down_m_s = motion.vd_m_s;
        }
        if (std::isfinite(motion.yaw_deg)) {
            hold_vel.yaw_deg = motion.yaw_deg;
        }
        std::string fc_error;
        if (!flight_control.set_ned_velocity(hold_vel, fc_error)) {
            SPDLOG_ERROR("E2E 迎头失败切回 Offboard 速度保活失败，取消二次尾追并切 Hold: error={}", fc_error);
            flight_control.clear_offboard();
            record_failure(reason + "（Offboard 速度保活切换失败: " + fc_error + "）", /*retryable=*/false);
            return false;
        }
        record_failure(std::move(reason), /*retryable=*/true);
        return true;
    }

    void sync_latest_target(Session& s, double now_s) {
        const auto updates = target_store.gcs_target_updates_after(s.locked_track_id, s.target_revision);
        if (updates.history.empty()) {
            return;
        }
        const auto& newest = updates.history.back();
        if (newest.timestamp_ms <= s.last_cue_timestamp_ms || !valid_geo_point(newest.geoPos)) {
            return;
        }
        const std::uint32_t next_seq = s.cue_sequence + 1;
        const auto cue = build_cue_measurement(newest, s.ned_origin, next_seq, now_s);
        const auto err = s.algorithm.push_cue(cue);
        if (err != plane::algorithm::E2eError::Ok) {
            const std::int64_t now_ms = plane::core::now_ms();
            if (!s.last_cue_warn_ms || now_ms - *s.last_cue_warn_ms >= kSummaryLogIntervalMs) {
                s.last_cue_warn_ms = now_ms;
                SPDLOG_WARN("E2E push_cue 失败: trackId={} error={}", newest.trackId,
                            plane::algorithm::e2e_error_name(err));
            }
            return;
        }
        s.cue_sequence = next_seq;
        s.last_cue_timestamp_ms = newest.timestamp_ms;
        s.latest_target = newest;
        s.last_cue_received_ms = updates.last_received_ms;
    }

    void check_auto_track_distance(Session& s, const plane::common::GeoPoint& own_geo, std::int64_t now_ms) {
        if (s.auto_lock_triggered.load(std::memory_order_acquire) || !s.latest_target || !s.last_cue_received_ms) {
            return;
        }
        if (now_ms - *s.last_cue_received_ms > config.midcourse_target_timeout_ms) {
            return;
        }
        if (!valid_geo_point(own_geo) || !valid_geo_point(s.latest_target->geoPos)) {
            return;
        }
        const double horizontal_distance_m = plane::geo::GeoCalculator::distance_m(own_geo, s.latest_target->geoPos);
        if (std::isfinite(horizontal_distance_m) && horizontal_distance_m < config.e2e_auto_track_distance_m) {
            s.auto_lock_triggered.store(true, std::memory_order_release);
            camera_control.set_task_auto_lock_enabled(true);
            SPDLOG_INFO(
                "E2E 靶机水平距离进入自动跟踪阈值，开启导引头自动锁定: trackId={} horizontal_distance_m={:.1f} "
                "auto_track_distance_m={:.1f}",
                s.locked_track_id, plane::core::normalize_log_zero(horizontal_distance_m, 1),
                plane::core::normalize_log_zero(config.e2e_auto_track_distance_m, 1));
        }
    }

    void sync_optical(Session& s, const plane::camera::PodOpticalState& optical, double now_s) {
        const bool new_frame = optical.frame_sequence > 0 && optical.frame_sequence != s.last_optical_sequence;
        const bool link_changed = optical.connected != s.last_optical_connected;
        if (!new_frame && !link_changed) {
            return;
        }
        const auto gim = build_gimbal_state(optical, s.seeker_type, now_s);
        const auto err = s.algorithm.push_gimbal_state(gim);
        if (err != plane::algorithm::E2eError::Ok) {
            const std::int64_t now_ms = plane::core::now_ms();
            if (!s.last_optical_warn_ms || now_ms - *s.last_optical_warn_ms >= kSummaryLogIntervalMs) {
                s.last_optical_warn_ms = now_ms;
                SPDLOG_WARN("E2E push_gimbal_state 失败: error={}", plane::algorithm::e2e_error_name(err));
            }
            return;
        }
        if (new_frame) {
            s.last_optical_sequence = optical.frame_sequence;
        }
        s.last_optical_connected = optical.connected;
        if (optical.connected && optical.tracking_valid) {
            s.ever_tracked_optically = true;
        }
    }

    void sleep_until_next_tick(Clock::time_point& next_tick) {
        next_tick += kControlPeriod;
        const auto after = Clock::now();
        if (next_tick < after) {
            next_tick = after;
        }
        std::unique_lock<std::mutex> wake_lock(wakeup_mutex);
        wakeup_cv.wait_until(wake_lock, next_tick, [this]() {
            return stop_requested.load(std::memory_order_acquire) || wake_immediate;
        });
        if (wake_immediate) {
            wake_immediate = false;
            next_tick = Clock::now();
        }
    }

    int active_timeout_ms() const {
        return config.anti_uav_guidance_mode == plane::core::AntiUavGuidanceMode::MidcourseE2e
                   ? config.e2e_terminal_timeout_ms
                   : config.e2e_timeout_ms;
    }

    void control_loop(std::shared_ptr<Session> s) {
        struct LoopExitGuard {
            Impl& self;
            ~LoopExitGuard() {
                {
                    std::lock_guard<std::mutex> lock(self.state_mutex);
                    self.loop_exited = true;
                }
                self.state_cv.notify_all();
            }
        } exit_guard{*this};

        auto next_tick = Clock::now();
        Clock::time_point last_step_time{};
        while (!stop_requested.load(std::memory_order_acquire)) {
            const auto tick_now = Clock::now();
            const std::int64_t now_ms = plane::core::now_ms();
            const double now_s = monotonic_seconds(tick_now);

            // 单线程原子消费 Prewarm -> Active 切换请求（位于 control_can_advance 检查之前，避免交班阻塞）。
            bool perform_activation = false;
            {
                std::lock_guard<std::mutex> lock(state_mutex);
                if (activate_requested && s->prewarm_only.load(std::memory_order_acquire)) {
                    activate_requested = false;
                    perform_activation = true;
                }
            }
            if (perform_activation) {
                if (!flight_control.control_can_advance()) {
                    {
                        std::lock_guard<std::mutex> lock(state_mutex);
                        activation_rejected = true;
                    }
                    state_cv.notify_all();
                    sleep_until_next_tick(next_tick);
                    continue;
                }
                const auto activation_optical = camera_control.optical_state();
                const bool already_tracking =
                    (activation_optical.connected && activation_optical.tracking_valid) ||
                    camera_control.tracking_valid();
                if (!already_tracking) {
                    SPDLOG_ERROR("midcourse_e2e 激活瞬间导引头未处于有效跟踪状态，中止交班: connected={} tracking_valid={}",
                                 activation_optical.connected, activation_optical.tracking_valid);
                    const auto activation_motion = flight_control.own_motion_state();
                    finish_retryable_strike_failure(*s, activation_motion, "E2E 激活瞬间导引头失锁");
                    return;
                }
                {
                    std::lock_guard<std::mutex> gimbal_lock(s->gimbal_mutex);
                    if (s->seeker_type == plane::common::SeekerType::TwoAxisGimbal && config.e2e_gaze_assist_enable) {
                        if (!s->task_gimbal_control_started) {
                            camera_control.begin_task_gimbal_control();
                            s->task_gimbal_control_started = true;
                        }
                        s->gimbal_yielded_to_tracker = already_tracking;
                    }
                }
                s->optical_loss_since.reset();
                s->session_start_ms.store(now_ms, std::memory_order_release);
                s->active_entered.store(true, std::memory_order_release);
                s->algorithm.set_mode(plane::algorithm::E2eMode::Active);
                s->prewarm_only.store(false, std::memory_order_release);
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    activated = true;
                }
                state_cv.notify_all();
                SPDLOG_INFO(
                    "E2E 预热会话已接管末端打击: trackId={} prewarm_elapsed_ms={} prewarm_step_count={} "
                    "timeout_ms={} optical_loss_timeout_ms={} v_max_m_s={:.2f} auto_lock_inherited={} "
                    "tracking_valid={}",
                    s->locked_track_id, now_ms - s->prewarm_start_ms, s->step_count.load(std::memory_order_relaxed),
                    active_timeout_ms(), config.e2e_optical_loss_timeout_ms,
                    plane::core::normalize_log_zero(config.e2e_v_max_m_s, 2),
                    s->auto_lock_triggered.load(std::memory_order_acquire), already_tracking);
            }

            if (!flight_control.control_can_advance()) {
                sleep_until_next_tick(next_tick);
                continue;
            }

            const bool in_prewarm = s->prewarm_only.load(std::memory_order_acquire);
            const std::int64_t elapsed_ms = now_ms - s->session_start_ms.load(std::memory_order_acquire);
            const int timeout_ms = active_timeout_ms();
            if (!in_prewarm && elapsed_ms > timeout_ms) {
                SPDLOG_ERROR("E2E 制导运行超时，触发安全退出: elapsed_ms={} timeout_ms={}", elapsed_ms, timeout_ms);
                const auto current_motion = flight_control.own_motion_state();
                finish_retryable_strike_failure(*s, current_motion,
                                                fmt::format("E2E 制导超时: timeout_ms={}", timeout_ms));
                return;
            }

            const auto motion = flight_control.own_motion_state();
            if (!motion.connected) {
                SPDLOG_ERROR("E2E {}期间飞控连接断开，停止控制", in_prewarm ? "后台预热" : "运行");
                if (!in_prewarm) {
                    release_task_gimbal(*s);
                    flight_control.clear_offboard();
                }
                record_failure("E2E 运行期间飞控连接断开");
                return;
            }

            const auto optical = camera_control.optical_state();
            sync_optical(*s, optical, now_s);
            if (!in_prewarm && config.anti_uav_guidance_mode == plane::core::AntiUavGuidanceMode::MidcourseE2e) {
                const bool optical_locked =
                    (optical.connected && optical.tracking_valid) || camera_control.tracking_valid();
                if (optical_locked) {
                    s->optical_loss_since.reset();
                } else {
                    if (!s->optical_loss_since) {
                        s->optical_loss_since = tick_now;
                    }
                    const auto loss_ms =
                        std::chrono::duration_cast<std::chrono::milliseconds>(tick_now - *s->optical_loss_since)
                            .count();
                    if (loss_ms >= config.e2e_optical_loss_timeout_ms) {
                        const bool reattack_armed = s->reattack_fallback_armed.load(std::memory_order_acquire);
                        SPDLOG_ERROR(
                            "midcourse_e2e 末端阶段导引头连续丢失目标超时，{}: loss_ms={} "
                            "optical_loss_timeout_ms={}",
                            reattack_armed ? "准备转入二次尾追" : "结束任务并切回 Hold 悬停", loss_ms,
                            config.e2e_optical_loss_timeout_ms);
                        finish_retryable_strike_failure(
                            *s, motion,
                            fmt::format("E2E 末端导引头连续丢失目标超时: loss_ms={} optical_loss_timeout_ms={}",
                                        loss_ms, config.e2e_optical_loss_timeout_ms));
                        return;
                    }
                }
            }
            sync_latest_target(*s, now_s);
            if (!in_prewarm) {
                check_auto_track_distance(*s, motion.geoPos, now_ms);
            }

            if (!in_prewarm && !s->active_entered.load(std::memory_order_acquire)) {
                {
                    std::lock_guard<std::mutex> gimbal_lock(s->gimbal_mutex);
                    if (s->task_gimbal_control_started) {
                        if (optical.tracking_valid || camera_control.tracking_valid()) {
                            if (!camera_control.set_task_gimbal_angles(std::nullopt)) {
                                release_task_gimbal_locked(*s);
                                SPDLOG_INFO("人工吊舱机械指令已接管，本次 E2E 停止任务云台角度控制");
                            } else if (!s->gimbal_yielded_to_tracker) {
                                s->gimbal_yielded_to_tracker = true;
                                SPDLOG_INFO("导引头在 E2E 预热阶段已进入有效跟踪，暂停任务云台角度下发");
                            }
                        } else {
                            if (s->gimbal_yielded_to_tracker) {
                                s->gimbal_yielded_to_tracker = false;
                                s->last_warmup_gimbal_ms.reset();
                            }
                            if (!s->last_warmup_gimbal_ms ||
                                now_ms - *s->last_warmup_gimbal_ms >= kWarmupGimbalRefreshMs) {
                                s->last_warmup_gimbal_ms = now_ms;
                                if (!camera_control.set_task_gimbal_angles(
                                        plane::camera::TaskGimbalAngles{0.0, config.e2e_caged_pitch_deg})) {
                                    release_task_gimbal_locked(*s);
                                    SPDLOG_INFO("人工吊舱机械指令已接管，本次 E2E 停止任务云台角度控制");
                                }
                            }
                        }
                    }
                }
                if (elapsed_ms >= config.e2e_warmup_duration_ms) {
                    s->algorithm.set_mode(plane::algorithm::E2eMode::Active);
                    s->active_entered.store(true, std::memory_order_release);
                    SPDLOG_INFO("E2E 预热完成，切入 Active 闭环追击: warmup_duration_ms={} v_max_m_s={:.2f}",
                                config.e2e_warmup_duration_ms,
                                plane::core::normalize_log_zero(config.e2e_v_max_m_s, 2));
                }
            }

            double dt_s = kNominalDtS;
            if (last_step_time != Clock::time_point{}) {
                dt_s = std::clamp(std::chrono::duration<double>(tick_now - last_step_time).count(), kMinStepDtS,
                                  kMaxStepDtS);
            }
            last_step_time = tick_now;

            plane::algorithm::E2eStepOutput out{};
            const auto err = s->algorithm.step(now_s, dt_s, &out);
            s->step_count.fetch_add(1, std::memory_order_relaxed);
            const bool active_now = !in_prewarm;

            if (out.safety_state != s->last_safety_state) {
                s->last_safety_state = out.safety_state;
                const char* safety_name = plane::algorithm::e2e_safety_state_name(out.safety_state);
                SPDLOG_WARN("E2E 安全仲裁状态切换: safety_state={} safety_intervened={}",
                            safety_name ? safety_name : "Unknown", out.safety_intervened);
            }

            const bool handover_requested = err != plane::algorithm::E2eError::Ok ||
                                            out.cmd_type == plane::algorithm::E2eFlightCmdType::Handover ||
                                            out.hold_fallback_requested;
            if (handover_requested) {
                const char* err_name = plane::algorithm::e2e_error_name(err);
                const char* safety_name = plane::algorithm::e2e_safety_state_name(out.safety_state);
                if (active_now && s->reattack_fallback_armed.load(std::memory_order_acquire) &&
                    err == plane::algorithm::E2eError::Ok &&
                    out.safety_state == plane::algorithm::E2eSafetyState::PassAbortLatched) {
                    SPDLOG_WARN(
                        "midcourse_e2e 首轮迎头触发 PassAbortLatched 越点改平交权，立即判定迎头失败并转入二次尾追");
                    finish_retryable_strike_failure(*s, motion, "E2E 迎头打击触发越点改平保护（PassAbortLatched）");
                    return;
                }
                std::string detail;
                if (err == plane::algorithm::E2eError::Ok &&
                    out.safety_state == plane::algorithm::E2eSafetyState::PassAbortLatched) {
                    SPDLOG_WARN(
                        "E2E PassAbortLatched 越点改平完成并交权（Handover），结束任务并切回 Hold: prewarm={}",
                        !active_now);
                    detail = "E2E 越点改平保护（PassAbortLatched）改平完成交权";
                } else {
                    SPDLOG_ERROR(
                        "E2E step 触发安全回退交权: prewarm={} cmd_type={} error={} valid={} "
                        "hold_fallback_requested={} safety_state={}",
                        !active_now, magic_enum::enum_name(out.cmd_type), err_name ? err_name : "Unknown", out.valid,
                        out.hold_fallback_requested, safety_name ? safety_name : "Unknown");
                    detail = fmt::format("E2E 安全回退: error={} safety_state={}", err_name ? err_name : "Unknown",
                                         safety_name ? safety_name : "Unknown");
                }
                if (active_now) {
                    release_task_gimbal(*s);
                    flight_control.clear_offboard();
                }
                record_failure(std::move(detail));
                return;
            }

            switch (out.cmd_type) {
                case plane::algorithm::E2eFlightCmdType::None:
                    if (active_now && out.mode == plane::algorithm::E2eMode::Active) {
                        SPDLOG_ERROR("E2E Active 态返回异常 cmd_type=None，触发安全回退");
                        release_task_gimbal(*s);
                        flight_control.clear_offboard();
                        record_failure("E2E Active 态输出异常（cmd_type=None）");
                        return;
                    }
                    break;

                case plane::algorithm::E2eFlightCmdType::BodyRateThrust:
                    if (active_now && out.mode == plane::algorithm::E2eMode::Active) {
                        if (out.safety_state == plane::algorithm::E2eSafetyState::PassAbortLatched &&
                            s->reattack_fallback_armed.load(std::memory_order_acquire)) {
                            SPDLOG_WARN(
                                "midcourse_e2e 首轮迎头触发 PassAbortLatched 越点改平保护，立即判定迎头失败并转入二次尾追");
                            finish_retryable_strike_failure(*s, motion,
                                                            "E2E 迎头打击触发越点改平保护（PassAbortLatched）");
                            return;
                        }
                        if (!out.valid || !out.px4_norm_thrust_valid) {
                            SPDLOG_ERROR(
                                "E2E 输出 BodyRateThrust 但设定值或推力标志无效，触发安全回退: valid={} "
                                "px4_norm_thrust_valid={}",
                                out.valid, out.px4_norm_thrust_valid);
                            release_task_gimbal(*s);
                            flight_control.clear_offboard();
                            record_failure("E2E 输出推力标志无效（px4_norm_thrust_valid=false）");
                            return;
                        }
                        plane::flight_control::BodyRateThrustSetpoint setpoint;
                        setpoint.body_rate_frd_rad_s = {out.body_rate_frd_rad_s[0], out.body_rate_frd_rad_s[1],
                                                        out.body_rate_frd_rad_s[2]};
                        setpoint.thrust_normalized = out.px4_norm_thrust;
                        std::string fc_error;
                        if (!flight_control.set_body_rate_thrust(setpoint, fc_error)) {
                            if (!flight_control.control_can_advance()) {
                                sleep_until_next_tick(next_tick);
                                continue;
                            }
                            SPDLOG_ERROR("E2E 下发 BodyRateThrust 失败: {}", fc_error);
                            release_task_gimbal(*s);
                            flight_control.clear_offboard();
                            record_failure("E2E 下发飞控角速率推力失败: " + fc_error);
                            return;
                        }

                        std::lock_guard<std::mutex> gimbal_lock(s->gimbal_mutex);
                        if (s->task_gimbal_control_started) {
                            if (out.safety_state == plane::algorithm::E2eSafetyState::PassAbortLatched) {
                                release_task_gimbal_locked(*s);
                                SPDLOG_INFO("E2E 进入 PassAbortLatched 越点改平保护，释放任务云台角度控制");
                            } else if (optical.tracking_valid || camera_control.tracking_valid()) {
                                if (!camera_control.set_task_gimbal_angles(std::nullopt)) {
                                    release_task_gimbal_locked(*s);
                                    SPDLOG_INFO("人工吊舱机械指令已接管，本次 E2E 永久停止凝视角度下发");
                                } else if (!s->gimbal_yielded_to_tracker) {
                                    s->gimbal_yielded_to_tracker = true;
                                    SPDLOG_INFO("导引头已进入有效跟踪状态，E2E 暂停凝视角度下发并让权给导引头跟踪环");
                                }
                            } else if (out.prelock_gaze_valid && std::isfinite(out.prelock_gaze_angles_rad[0]) &&
                                       std::isfinite(out.prelock_gaze_angles_rad[1])) {
                                const double yaw_deg = out.prelock_gaze_angles_rad[0] * kRadToDeg;
                                const double pitch_deg = out.prelock_gaze_angles_rad[1] * kRadToDeg;
                                if (!camera_control.set_task_gimbal_angles(
                                        plane::camera::TaskGimbalAngles{yaw_deg, pitch_deg})) {
                                    release_task_gimbal_locked(*s);
                                    SPDLOG_INFO("人工吊舱机械指令已接管，本次 E2E 永久停止凝视角度下发");
                                } else if (s->gimbal_yielded_to_tracker) {
                                    s->gimbal_yielded_to_tracker = false;
                                    SPDLOG_INFO("导引头光学跟踪失锁，E2E 自动恢复凝视角度引导重捕目标");
                                }
                            }
                        }
                    }
                    break;

                case plane::algorithm::E2eFlightCmdType::VelocityYaw:
                    SPDLOG_ERROR("E2E 收到未启用的 VelocityYaw 输出，触发安全回退");
                    if (active_now) {
                        release_task_gimbal(*s);
                        flight_control.clear_offboard();
                    }
                    record_failure("E2E 收到未启用的 VelocityYaw 输出");
                    return;

                case plane::algorithm::E2eFlightCmdType::Handover:
                    // 已在 handover_requested 分支统一处理。
                    break;
            }

            if (!s->last_summary_log_ms || now_ms - *s->last_summary_log_ms >= kSummaryLogIntervalMs) {
                s->last_summary_log_ms = now_ms;
                const char* safety_name = plane::algorithm::e2e_safety_state_name(out.safety_state);
                SPDLOG_INFO(
                    "E2E 运行状态: mode={} prewarm={} safety_state={} body_rate_frd_rad_s=[{:.2f}, {:.2f}, {:.2f}] "
                    "px4_norm_thrust={:.3f} estimated_target_range_m={:.1f} tracking_valid={} auto_lock_triggered={}",
                    magic_enum::enum_name(out.mode), !active_now, safety_name ? safety_name : "Unknown",
                    plane::core::normalize_log_zero(out.body_rate_frd_rad_s[0], 2),
                    plane::core::normalize_log_zero(out.body_rate_frd_rad_s[1], 2),
                    plane::core::normalize_log_zero(out.body_rate_frd_rad_s[2], 2),
                    plane::core::normalize_log_zero(out.px4_norm_thrust, 3),
                    plane::core::normalize_log_zero(out.estimated_target_range_m, 1), optical.tracking_valid,
                    s->auto_lock_triggered.load(std::memory_order_acquire));
            }

            sleep_until_next_tick(next_tick);
        }
    }

    bool start_session_locked(const std::string& target_track_id, std::uint64_t target_revision, bool prewarm_only,
                              std::string& error) {
        const auto seeker_type = plane::core::seeker_type_for_pod_model(config.pod_model);
        if (seeker_type == plane::common::SeekerType::Unknown) {
            error = "无法根据 pod_model 启动 E2E 制导: pod_model=" +
                    (config.pod_model.empty() ? std::string("<空>") : config.pod_model);
            return false;
        }
        if (config.e2e_config_file.empty()) {
            error = "缺少 E2E 配置文件路径 e2e.config_file";
            return false;
        }
        if (!validate_e2e_seeker_match(config.e2e_config_file, config.pod_model, error)) {
            return false;
        }

        const auto motion = flight_control.own_motion_state();
        if (!motion.connected || !motion.position_valid || !valid_geo_point(motion.geoPos)) {
            error = prewarm_only ? "E2E 后台预热启动失败: 飞控未连接或本机位置遥测不可用"
                                 : "E2E 启动失败: 飞控未连接或本机位置遥测不可用";
            return false;
        }

        std::string locked_track_id;
        if (!resolve_track(target_track_id, target_revision, locked_track_id, error)) {
            return false;
        }

        auto s = std::make_shared<Session>();
        s->seeker_type = seeker_type;
        s->ned_origin = motion.geoPos;
        s->locked_track_id = std::move(locked_track_id);
        s->target_revision = target_revision;
        s->prewarm_only.store(prewarm_only, std::memory_order_release);
        const std::int64_t start_now_ms = plane::core::now_ms();
        s->prewarm_start_ms = start_now_ms;
        s->session_start_ms.store(start_now_ms, std::memory_order_release);

        const std::string e2e_log_dir =
            (std::filesystem::path(config.log_dir.empty() ? "logs" : config.log_dir) / "e2e").string();
        std::error_code ec;
        std::filesystem::create_directories(e2e_log_dir, ec);
        if (ec) {
            SPDLOG_WARN("创建 E2E 黑匣子日志目录失败: path={} error={}", e2e_log_dir, ec.message());
        }

        SPDLOG_INFO("E2E 算法 E2eAlgorithm::init 输入: config_file={} log_dir={} pod_model={} seeker_type={} prewarm={}",
                    config.e2e_config_file, e2e_log_dir, config.pod_model, magic_enum::enum_name(seeker_type),
                    prewarm_only);
        const auto init_err = s->algorithm.init(config.e2e_config_file, e2e_log_dir);
        if (init_err != plane::algorithm::E2eError::Ok) {
            const char* detail = s->algorithm.last_error();
            error = std::string("E2E init 失败: error=") + plane::algorithm::e2e_error_name(init_err) +
                    (detail && detail[0] != '\0' ? std::string(" detail=") + detail : std::string{});
            return false;
        }
        const auto vmax_err = s->algorithm.set_vmax(config.e2e_v_max_m_s);
        if (vmax_err != plane::algorithm::E2eError::Ok) {
            error = std::string("E2E set_vmax 失败: error=") + plane::algorithm::e2e_error_name(vmax_err);
            return false;
        }

        const double now_s = monotonic_seconds(Clock::now());
        const auto initial_motion = flight_control.own_motion_state();
        plane::algorithm::E2eOwnState initial_own{};
        if (!build_own_state(initial_motion, s->ned_origin, initial_own)) {
            error = "E2E 启动失败: 本机状态数值非法";
            return false;
        }
        const auto own_err = s->algorithm.push_own_state(initial_own);
        if (own_err != plane::algorithm::E2eError::Ok) {
            error = std::string("E2E push_own_state 失败: error=") + plane::algorithm::e2e_error_name(own_err);
            return false;
        }

        const auto initial_optical = camera_control.optical_state();
        sync_optical(*s, initial_optical, now_s);
        sync_latest_target(*s, now_s);
        if (!prewarm_only) {
            check_auto_track_distance(*s, initial_motion.geoPos, start_now_ms);
        }

        s->algorithm.set_mode(plane::algorithm::E2eMode::Warmup);
        if (!prewarm_only && seeker_type == plane::common::SeekerType::TwoAxisGimbal &&
            config.e2e_gaze_assist_enable) {
            camera_control.begin_task_gimbal_control();
            s->task_gimbal_control_started = true;
        }

        {
            std::lock_guard<std::mutex> state_lock(state_mutex);
            failed = false;
            failure_retryable = false;
            failure_reason.clear();
            activate_requested = false;
            activated = false;
            activation_rejected = false;
            loop_exited = false;
        }
        {
            std::lock_guard<std::mutex> wake_lock(wakeup_mutex);
            wake_immediate = false;
        }
        stop_requested.store(false, std::memory_order_release);
        session = s;

        // 注册高频飞控遥测回调，实时喂入姿态缓冲以支撑 Slerp 消旋。
        flight_control.set_motion_state_listener([s](const plane::flight_control::OwnMotionState& sample) {
            plane::algorithm::E2eOwnState pushed{};
            if (!build_own_state(sample, s->ned_origin, pushed)) {
                return;
            }
            std::lock_guard<std::mutex> alg_lock(s->algorithm_mutex);
            if (!s->listener_active) {
                return;
            }
            static_cast<void>(s->algorithm.push_own_state(pushed));
        });

        try {
            control_thread = std::thread([this, s]() { control_loop(s); });
        } catch (...) {
            flight_control.set_motion_state_listener({});
            release_task_gimbal(*s);
            session.reset();
            throw;
        }
        if (prewarm_only) {
            SPDLOG_INFO(
                "E2E 后台预热会话已启动: trackId={} ned_origin={{latitude={:.6f} longitude={:.6f} altitude={:.1f}}} "
                "warmup_duration_ms={} v_max_m_s={:.2f}",
                s->locked_track_id, s->ned_origin.latitude, s->ned_origin.longitude, s->ned_origin.altitude,
                config.e2e_warmup_duration_ms, plane::core::normalize_log_zero(config.e2e_v_max_m_s, 2));
        } else {
            SPDLOG_INFO(
                "E2E 会话已启动: trackId={} ned_origin={{latitude={:.6f} longitude={:.6f} altitude={:.1f}}} "
                "auto_track_distance_m={:.1f} timeout_ms={} optical_loss_timeout_ms={} warmup_duration_ms={} "
                "v_max_m_s={:.2f} gaze_assist_enable={}",
                s->locked_track_id, s->ned_origin.latitude, s->ned_origin.longitude, s->ned_origin.altitude,
                plane::core::normalize_log_zero(config.e2e_auto_track_distance_m, 1), active_timeout_ms(),
                config.e2e_optical_loss_timeout_ms, config.e2e_warmup_duration_ms,
                plane::core::normalize_log_zero(config.e2e_v_max_m_s, 2), config.e2e_gaze_assist_enable);
        }
        return true;
    }

    void flush_deferred_sessions_locked() {
        for (auto& deferred : deferred_flush_sessions) {
            if (deferred) {
                deferred->algorithm.flush_log();
            }
        }
        deferred_flush_sessions.clear();
    }

    void stop_locked(bool flush_log = true) {
        if (session) {
            flight_control.set_motion_state_listener({});
        }
        {
            std::lock_guard<std::mutex> state_lock(state_mutex);
            stop_requested.store(true, std::memory_order_release);
            activate_requested = false;
        }
        state_cv.notify_all();
        notify_control_thread(/*immediate=*/true);
        if (control_thread.joinable()) {
            control_thread.join();
        }
        if (session) {
            auto s = std::move(session);
            release_task_gimbal(*s);
            {
                std::lock_guard<std::mutex> alg_lock(s->algorithm_mutex);
                s->listener_active = false;
            }
            // control_thread 已 join 且 listener_active 已在锁内关闭，此处无并发访问。
            s->algorithm.set_mode(plane::algorithm::E2eMode::Idle);
            if (flush_log) {
                s->algorithm.flush_log();
            } else {
                // 急停抢占跳过阻塞式 fsync，暂存会话到下次正常停止或析构时落盘，避免丢失黑匣子日志。
                deferred_flush_sessions.push_back(s);
            }
            SPDLOG_INFO(
                "E2E 会话已结束: trackId={} step_count={} auto_lock_triggered={} ever_tracked_optically={} "
                "flush_deferred={}",
                s->locked_track_id, s->step_count.load(std::memory_order_relaxed),
                s->auto_lock_triggered.load(std::memory_order_acquire), s->ever_tracked_optically, !flush_log);
        }
        if (flush_log) {
            flush_deferred_sessions_locked();
        }
    }

    const plane::core::AppConfig& config;
    plane::flight_control::FlightControlApi& flight_control;
    plane::state::StateStoreApi& state_store;
    plane::target::TargetStoreApi& target_store;
    plane::camera::CameraControlApi& camera_control;

    mutable std::mutex lifecycle_mutex;
    mutable std::mutex state_mutex;
    std::condition_variable state_cv;
    std::mutex wakeup_mutex;
    std::condition_variable wakeup_cv;
    bool wake_immediate = false;
    std::shared_ptr<Session> session;
    std::vector<std::shared_ptr<Session>> deferred_flush_sessions;
    std::thread control_thread;
    std::atomic<bool> stop_requested{false};
    bool failed = false;
    bool failure_retryable = false;
    std::string failure_reason;
    bool activate_requested = false;
    bool activated = false;
    bool activation_rejected = false;
    bool loop_exited = false;
};

E2eController::E2eController(const plane::core::AppConfig& config,
                             plane::flight_control::FlightControlApi& flight_control,
                             plane::state::StateStoreApi& state_store, plane::target::TargetStoreApi& target_store,
                             plane::camera::CameraControlApi& camera_control)
    : impl_(std::make_unique<Impl>(config, flight_control, state_store, target_store, camera_control)) {}

E2eController::~E2eController() { stop(); }

bool E2eController::begin(const std::string& target_track_id, std::uint64_t target_revision, std::string& error) {
    std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
    impl_->stop_locked();
    return impl_->start_session_locked(target_track_id, target_revision, /*prewarm_only=*/false, error);
}

bool E2eController::begin_prewarm(const std::string& target_track_id, std::uint64_t target_revision,
                                  std::string& error) {
    std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
    impl_->stop_locked();
    return impl_->start_session_locked(target_track_id, target_revision, /*prewarm_only=*/true, error);
}

bool E2eController::activate_or_begin(const std::string& target_track_id, std::uint64_t target_revision,
                                      std::string& error, bool reattack_fallback_armed, bool* retryable_out) {
    if (retryable_out) {
        *retryable_out = false;
    }
    bool wait_for_activation = false;
    {
        std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
        if (impl_->session && impl_->session->prewarm_only.load(std::memory_order_acquire)) {
            std::lock_guard<std::mutex> state_lock(impl_->state_mutex);
            if (impl_->failed) {
                error = impl_->failure_reason;
                if (retryable_out) {
                    *retryable_out = impl_->failure_retryable;
                }
                return false;
            }
            if (!impl_->loop_exited) {
                impl_->session->reattack_fallback_armed.store(reattack_fallback_armed, std::memory_order_release);
                impl_->activate_requested = true;
                impl_->activated = false;
                impl_->activation_rejected = false;
                wait_for_activation = true;
            }
        }
    }
    if (wait_for_activation) {
        impl_->notify_control_thread(/*immediate=*/true);
        bool activated = false;
        bool failed = false;
        bool retryable = false;
        bool rejected = false;
        {
            std::unique_lock<std::mutex> state_lock(impl_->state_mutex);
            impl_->state_cv.wait_for(state_lock, std::chrono::milliseconds(500), [this]() {
                return impl_->activated || impl_->activation_rejected || impl_->failed || impl_->loop_exited ||
                       impl_->stop_requested.load(std::memory_order_acquire);
            });
            activated = impl_->activated;
            failed = impl_->failed;
            retryable = impl_->failure_retryable;
            rejected = impl_->activation_rejected;
            if (!activated) {
                impl_->activate_requested = false;
                if (failed) {
                    error = impl_->failure_reason;
                }
            }
        }
        if (retryable_out) {
            *retryable_out = retryable;
        }
        if (activated) {
            return true;
        }
        if (rejected) {
            error = "当前执行因飞控模式切换已中止";
            return false;
        }
        {
            std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
            impl_->stop_locked();
        }
        if (!failed && !retryable) {
            impl_->flight_control.clear_offboard();
        }
        if (!failed) {
            error = "E2E 预热会话激活失败或控制线程已退出";
        }
        return false;
    }
    return begin(target_track_id, target_revision, error);
}

bool E2eController::prewarm_ready(std::int64_t* elapsed_ms_out) const {
    std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
    if (!impl_->session || !impl_->session->prewarm_only.load(std::memory_order_acquire)) {
        if (elapsed_ms_out) *elapsed_ms_out = 0;
        return false;
    }
    {
        std::lock_guard<std::mutex> state_lock(impl_->state_mutex);
        if (impl_->failed) {
            if (elapsed_ms_out) *elapsed_ms_out = 0;
            return false;
        }
    }
    const std::int64_t elapsed_ms = plane::core::now_ms() - impl_->session->prewarm_start_ms;
    if (elapsed_ms_out) {
        *elapsed_ms_out = elapsed_ms;
    }
    return elapsed_ms >= impl_->config.e2e_warmup_duration_ms;
}

void E2eController::handoff_auto_lock(bool auto_lock_requested) {
    std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
    if (impl_->session && auto_lock_requested) {
        impl_->session->auto_lock_triggered.store(true, std::memory_order_release);
    }
}

E2eController::Status E2eController::poll(std::string& error, bool* retryable_out) {
    std::lock_guard<std::mutex> lock(impl_->state_mutex);
    if (retryable_out) {
        *retryable_out = impl_->failed && impl_->failure_retryable;
    }
    if (impl_->failed) {
        error = impl_->failure_reason;
        return Status::Failure;
    }
    return Status::Running;
}

void E2eController::stop(bool flush_log) {
    std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
    impl_->stop_locked(flush_log);
}

void E2eController::flush_deferred_logs() {
    std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
    impl_->flush_deferred_sessions_locked();
}

}  // namespace plane::task

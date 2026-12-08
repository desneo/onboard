#include "task/nodes/e2e_controller.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

#include "algorithm/e2e_alg.h"
#include "communication/communication_events.h"
#include "core/time_utils.h"
#include "geo/geo_tool.h"

namespace plane::task {
namespace {

constexpr double kEarthRadiusM = 6378137.0;
constexpr double kDegToRad = 0.017453292519943295769;
constexpr double kRadToDeg = 57.2957795130823208768;
constexpr double kDefaultTargetFreshTimeoutS = 5.0;

bool is_valid_geo_horizontal(const plane::model::GeoPoint& point) {
    return std::isfinite(point.latitude) && std::isfinite(point.longitude) &&
           (std::abs(point.latitude) > 1.0e-6 || std::abs(point.longitude) > 1.0e-6);
}

plane::algorithm::E2eOwnState to_e2e_own(const plane::flight_control::HighRateOwnTelemetry& raw) {
    plane::algorithm::E2eOwnState out;
    out.frame = plane::algorithm::E2ePositionFrame::Ned;
    out.local_position_valid = raw.local_position_valid;
    for (int i = 0; i < 3; ++i) {
        out.local_position[i] = raw.position_ned_m[i];
        out.velocity_ned_m_s[i] = raw.velocity_ned_m_s[i];
        out.body_rate_frd_rad_s[i] = raw.body_rate_frd_rad_s[i];
    }
    for (int i = 0; i < 4; ++i) {
        out.quaternion_frd_to_ned[i] = raw.quaternion_wxyz[i];
    }
    out.agl_valid = raw.agl_valid;
    out.agl_m = raw.agl_m;
    out.hover_thrust_estimate_valid = raw.hover_thrust_valid;
    out.hover_thrust_estimate = raw.hover_thrust;
    out.receive_time_s = raw.receive_time_s;
    return out;
}

plane::algorithm::E2eGimbalState to_e2e_gimbal(const plane::camera::PodOpticalMeasurement& m) {
    plane::algorithm::E2eGimbalState g;
    g.connected = m.connected;
    g.receive_time_s = m.receive_time_s;
    g.optical_stamp_valid = true;
    g.optical_stamp_s = m.receive_time_s;
    g.packet_sequence_valid = (m.sequence != 0);
    g.packet_sequence = m.sequence;
    g.frame_yaw_rad = m.frame_yaw_rad;
    g.frame_pitch_rad = m.frame_pitch_rad;
    g.frame_rate_valid = m.frame_rate_valid;
    g.frame_yaw_rate_rad_s = m.frame_yaw_rate_rad_s;
    g.frame_pitch_rate_rad_s = m.frame_pitch_rate_rad_s;
    g.yaw_misalignment_rad = m.yaw_misalignment_rad;
    g.pitch_misalignment_rad = m.pitch_misalignment_rad;
    g.los_rate_valid = m.los_rate_valid;
    g.yaw_los_rate_rad_s = m.yaw_los_rate_rad_s;
    g.pitch_los_rate_rad_s = m.pitch_los_rate_rad_s;
    g.track_status =
        m.tracking ? plane::algorithm::E2eTrackStatus::Tracking : plane::algorithm::E2eTrackStatus::Searching;
    return g;
}

void project_geo_to_enu(const plane::model::GeoPoint& target, const plane::model::GeoPoint& origin, double enu[3]) {
    const double lat0 = origin.latitude * kDegToRad;
    const double dlat = (target.latitude - origin.latitude) * kDegToRad;
    const double dlon = (target.longitude - origin.longitude) * kDegToRad;
    enu[0] = kEarthRadiusM * std::cos(lat0) * dlon;
    enu[1] = kEarthRadiusM * dlat;
    enu[2] = target.altitude - origin.altitude;
}

}  // namespace

struct E2eController::Impl {
    Impl(plane::core::EventBus& event_bus_v, const plane::core::AppConfig& config_v,
         plane::flight_control::FlightControlApi& flight_control_v, plane::state::StateStoreApi& state_store_v,
         plane::target::TargetStoreApi& target_store_v, plane::camera::CameraControlApi* camera_control_v)
        : event_bus(event_bus_v),
          config(config_v),
          flight_control(flight_control_v),
          state_store(state_store_v),
          target_store(target_store_v),
          camera_control(camera_control_v) {}

    plane::model::VehicleState current_own_vehicle_state() const {
        auto fc_state = flight_control.own_state();
        if (is_valid_geo_horizontal(fc_state.geoPos) || is_valid_geo_horizontal(fc_state.startPos)) {
            return fc_state;
        }
        return state_store.own_state();
    }

    void push_cue_snapshot(const plane::target::TargetSnapshot& snap) {
        plane::model::GeoPoint origin;
        {
            std::lock_guard<std::mutex> lock(origin_mutex);
            if (!geo_origin_valid) return;
            origin = geo_origin;
        }
        if (!is_valid_geo_horizontal(snap.target.geoPos) || !std::isfinite(snap.target.geoPos.altitude)) {
            return;
        }
        plane::algorithm::E2eCueMeasurement cue;
        cue.present = true;
        cue.frame = plane::algorithm::E2ePositionFrame::Enu;
        cue.local_position_valid = true;
        project_geo_to_enu(snap.target.geoPos, origin, cue.local_position);
        cue.sequence = snap.sequence;
        cue.source_time_valid = (snap.target.timestamp_ms > 0);
        cue.source_time_s = static_cast<double>(snap.target.timestamp_ms) * 1.0e-3;
        cue.receive_time_s = snap.receive_time_s > 0.0 ? snap.receive_time_s : plane::core::mono_now_s();
        alg.push_cue(cue);
    }

    void maybe_enable_auto_track(
        const std::string& track_id, const plane::target::TargetSnapshot& snap,
        const std::optional<plane::flight_control::HighRateOwnTelemetry>& own_high_rate, double now_s) {
        if (!camera_control || config.e2e_auto_track_distance_m <= 0.0 ||
            auto_track_requested.load(std::memory_order_acquire)) {
            return;
        }
        if (!is_valid_geo_horizontal(snap.target.geoPos)) {
            return;
        }
        const double max_age_s = config.midcourse_target_timeout_ms > 0
                                     ? static_cast<double>(config.midcourse_target_timeout_ms) * 1.0e-3
                                     : kDefaultTargetFreshTimeoutS;
        if (snap.receive_time_s > 0.0 && (now_s - snap.receive_time_s) > max_age_s) {
            return;
        }

        double horizontal_distance_m = std::numeric_limits<double>::quiet_NaN();
        const auto vehicle = current_own_vehicle_state();
        if (is_valid_geo_horizontal(vehicle.geoPos)) {
            horizontal_distance_m = plane::geo::GeoCalculator::distance_m(vehicle.geoPos, snap.target.geoPos);
        } else if (own_high_rate && own_high_rate->local_position_valid) {
            plane::model::GeoPoint origin;
            bool has_origin = false;
            {
                std::lock_guard<std::mutex> lock(origin_mutex);
                has_origin = geo_origin_valid;
                origin = geo_origin;
            }
            if (has_origin) {
                double target_enu[3] = {0.0, 0.0, 0.0};
                project_geo_to_enu(snap.target.geoPos, origin, target_enu);
                const double dn = target_enu[1] - own_high_rate->position_ned_m[0];
                const double de = target_enu[0] - own_high_rate->position_ned_m[1];
                horizontal_distance_m = std::hypot(dn, de);
            }
        }

        if (!std::isfinite(horizontal_distance_m) || horizontal_distance_m >= config.e2e_auto_track_distance_m) {
            return;
        }
        if (!auto_track_requested.exchange(true, std::memory_order_acq_rel)) {
            camera_control->set_task_auto_lock_enabled(true);
            SPDLOG_INFO(
                "E2E 靶机水平距离小于阈值，已请求导引头自动跟踪: trackId={} 水平距离={:.2f}米 "
                "auto_track_distance_m={:.2f}",
                track_id, horizontal_distance_m, config.e2e_auto_track_distance_m);
        }
    }

    void refresh_origin_if_needed(const plane::flight_control::HighRateOwnTelemetry& own) {
        std::lock_guard<std::mutex> lock(origin_mutex);
        if (geo_origin_valid) return;
        const auto state = current_own_vehicle_state();
        if (own.local_position_valid && is_valid_geo_horizontal(state.geoPos) && std::isfinite(state.geoPos.altitude)) {
            // 按当前 EKF 局部 NED 与 WGS84 经纬高反推局部原点，确保雷达投影与 PX4 LOCAL_POSITION_NED 严格同源。
            const double lat0 = state.geoPos.latitude * kDegToRad;
            geo_origin.latitude = state.geoPos.latitude - (own.position_ned_m[0] / kEarthRadiusM) * kRadToDeg;
            geo_origin.longitude = state.geoPos.longitude -
                                   (own.position_ned_m[1] / (kEarthRadiusM * std::max(1.0e-4, std::cos(lat0)))) *
                                       kRadToDeg;
            geo_origin.altitude = state.geoPos.altitude + own.position_ned_m[2];
            geo_origin_valid = true;
            SPDLOG_INFO(
                "E2E 局部切平面原点已与飞控局部坐标系对齐: latitude={:.7f} longitude={:.7f} altitude={:.2f} "
                "startPos.altitude={:.2f}",
                geo_origin.latitude, geo_origin.longitude, geo_origin.altitude, state.startPos.altitude);
        } else if (is_valid_geo_horizontal(state.startPos) && std::isfinite(state.startPos.altitude)) {
            geo_origin = state.startPos;
            geo_origin_valid = true;
        }
    }

    void on_gcs_target(const plane::model::GcsTarget& target) {
        if (!active.load(std::memory_order_acquire)) return;
        std::string track_id;
        {
            std::lock_guard<std::mutex> lock(state_mutex);
            if (locked_track_id.empty()) {
                const auto targets = target_store.gcs_targets();
                if (targets.size() == 1) {
                    locked_track_id = targets.front().trackId;
                    target_store.lock_required_gcs_target(locked_track_id);
                } else {
                    return;
                }
            }
            track_id = locked_track_id;
        }
        if (target.trackId != track_id) return;
        if (const auto snap = target_store.gcs_target_snapshot(track_id)) {
            push_cue_snapshot(*snap);
            maybe_enable_auto_track(track_id, *snap, flight_control.latest_high_rate_own(), plane::core::mono_now_s());
        }
    }

    void release_task_gimbal_locked(const char* reason) {
        const bool was_released = gaze_released.exchange(true, std::memory_order_acq_rel);
        const bool had_started = task_gimbal_started;
        if (task_gimbal_started && camera_control) {
            camera_control->set_task_gimbal_angles(std::nullopt);
            camera_control->end_task_gimbal_control();
            task_gimbal_started = false;
        }
        if (had_started && !was_released) {
            SPDLOG_INFO("E2E 吊舱预锁凝视交还控制权: 原因={}", reason);
        }
    }

    void release_task_gimbal(const char* reason) {
        std::lock_guard<std::mutex> lock(pod_cmd_mutex);
        release_task_gimbal_locked(reason);
    }

    bool can_use_task_gimbal() const {
        if (!camera_control || !config.e2e_gaze_assist_enable) {
            return false;
        }
        if (camera_control->can_move()) {
            return true;
        }
        const auto latest = camera_control->latest_optical_measurement();
        return latest && latest->can_move;
    }

    void handle_pod_control(bool is_check, bool active_entered, const plane::algorithm::E2eStepOutput& out) {
        if (is_check || !camera_control) {
            return;
        }
        std::lock_guard<std::mutex> lock(pod_cmd_mutex);
        if (out.safety_state == plane::algorithm::E2eSafetyState::PassAbortLatched) {
            release_task_gimbal_locked("PassAbortLatched");
            return;
        }
        if (camera_control->tracking_valid()) {
            release_task_gimbal_locked("tracking_valid");
            return;
        }
        if (gaze_released.load(std::memory_order_acquire) || !can_use_task_gimbal()) {
            return;
        }
        if (!task_gimbal_started) {
            camera_control->begin_task_gimbal_control();
            task_gimbal_started = true;
        }

        if (!active_entered) {
            const plane::camera::TaskGimbalAngles cage{0.0, config.e2e_caged_pitch_deg};
            if (!camera_control->set_task_gimbal_angles(cage)) {
                release_task_gimbal_locked("预热阶段人工接管");
            }
            return;
        }

        if (out.prelock_gaze_valid) {
            const plane::camera::TaskGimbalAngles target{
                out.prelock_gaze_angles_rad[0] * kRadToDeg,
                out.prelock_gaze_angles_rad[1] * kRadToDeg,
            };
            if (!camera_control->set_task_gimbal_angles(target)) {
                release_task_gimbal_locked("闭环阶段人工接管");
            }
        } else {
            camera_control->set_task_gimbal_angles(std::nullopt);
        }
    }

    void worker_loop() {
        using Clock = std::chrono::steady_clock;
        const double hz = std::max(1.0, config.e2e_control_hz);
        const double nom_dt_s = 1.0 / hz;
        const auto period = std::chrono::nanoseconds(std::llround(1.0e9 / hz));
        const bool is_check = (config.e2e_guidance_mode == "e2e_check");
        const double start_s = plane::core::mono_now_s();
        double last_step_s = start_s - nom_dt_s;
        bool active_entered = is_check;

        if (!is_check) {
            std::lock_guard<std::mutex> lock(pod_cmd_mutex);
            if (!gaze_released.load(std::memory_order_acquire) && can_use_task_gimbal() &&
                !camera_control->tracking_valid()) {
                camera_control->begin_task_gimbal_control();
                task_gimbal_started = true;
            }
        }

        if (is_check) {
            alg.set_mode(plane::algorithm::E2eMode::CheckFlight);
        } else {
            alg.set_mode(plane::algorithm::E2eMode::Warmup);
        }

        auto next_tick = Clock::now();
        while (active.load(std::memory_order_acquire)) {
            if (!flight_control.control_can_advance()) {
                next_tick += period;
                std::this_thread::sleep_until(next_tick);
                continue;
            }
            const double now_s = plane::core::mono_now_s();
            const double raw_dt = now_s - last_step_s;
            const double dt_s = std::clamp(std::isfinite(raw_dt) ? raw_dt : nom_dt_s, 0.002, 0.20);
            last_step_s = now_s;

            if (!is_check && !active_entered && (now_s - start_s) >= config.e2e_warmup_s) {
                alg.set_mode(plane::algorithm::E2eMode::Active);
                active_entered = true;
                SPDLOG_INFO("E2E 预热完成，无扰切入 Active 闭环: warmup_s={:.2f}", now_s - start_s);
            }

            const auto own = flight_control.latest_high_rate_own();
            if (own) {
                refresh_origin_if_needed(*own);
                alg.push_own_state(to_e2e_own(*own));
            }
            if (!is_check) {
                std::string track_id;
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    track_id = locked_track_id;
                }
                if (!track_id.empty()) {
                    if (const auto snap = target_store.gcs_target_snapshot(track_id)) {
                        push_cue_snapshot(*snap);
                        maybe_enable_auto_track(track_id, *snap, own, now_s);
                    }
                }
            }

            plane::algorithm::E2eStepOutput out;
            const auto err = alg.step(now_s, dt_s, &out);
            if (err != plane::algorithm::E2eError::Ok || !out.valid || out.hold_fallback_requested) {
                const std::string reason = fmt::format(
                    "E2E step 异常或安全护栏请求切回 Hold: error={} valid={} hold_fallback_requested={} "
                    "safety_state={}",
                    plane::algorithm::e2e_error_name(err), out.valid, out.hold_fallback_requested,
                    plane::algorithm::e2e_safety_state_name(out.safety_state));
                SPDLOG_ERROR("{}", reason);
                release_task_gimbal("算法异常或安全回退");
                flight_control.clear_offboard();
                std::string hold_err;
                flight_control.hold(hold_err);
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    failure_detail = reason;
                }
                failed.store(true, std::memory_order_release);
                active.store(false, std::memory_order_release);
                break;
            }

            std::string cmd_err;
            bool send_ok = true;
            if (out.cmd_type == plane::algorithm::E2eFlightCmdType::BodyRateThrust && out.px4_norm_thrust_valid) {
                plane::flight_control::AttitudeRateSetpoint sp;
                sp.roll_rate_rad_s = out.body_rate_frd_rad_s[0];
                sp.pitch_rate_rad_s = out.body_rate_frd_rad_s[1];
                sp.yaw_rate_rad_s = out.body_rate_frd_rad_s[2];
                sp.thrust_value = out.px4_norm_thrust;
                send_ok = flight_control.set_attitude_rate(sp, cmd_err);
            } else if (out.cmd_type == plane::algorithm::E2eFlightCmdType::VelocityYaw) {
                plane::model::NedVelocity vel;
                vel.north_m_s = out.velocity_ned_m_s[0];
                vel.east_m_s = out.velocity_ned_m_s[1];
                vel.down_m_s = out.velocity_ned_m_s[2];
                vel.yaw_deg = out.yaw_rad * kRadToDeg;
                send_ok = flight_control.set_ned_velocity(vel, cmd_err);
            }
            if (!send_ok && flight_control.control_can_advance()) {
                SPDLOG_ERROR("E2E 飞控设定值下发失败: {}", cmd_err);
                release_task_gimbal("飞控指令下发失败");
                flight_control.clear_offboard();
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    failure_detail = cmd_err;
                }
                failed.store(true, std::memory_order_release);
                active.store(false, std::memory_order_release);
                break;
            }

            handle_pod_control(is_check, active_entered, out);

            if (is_check && out.check_completed) {
                SPDLOG_INFO("E2E CheckFlight 6 段体检完成，切回 Hold 并落盘日志: check_total_elapsed_s={:.2f}",
                            out.check_total_elapsed_s);
                flight_control.clear_offboard();
                std::string hold_err;
                flight_control.hold(hold_err);
                completed.store(true, std::memory_order_release);
                active.store(false, std::memory_order_release);
                break;
            }

            next_tick += period;
            std::this_thread::sleep_until(next_tick);
        }
        release_task_gimbal("控制线程退出");
        alg.flush_log();
    }

    plane::core::EventBus& event_bus;
    const plane::core::AppConfig& config;
    plane::flight_control::FlightControlApi& flight_control;
    plane::state::StateStoreApi& state_store;
    plane::target::TargetStoreApi& target_store;
    plane::camera::CameraControlApi* camera_control;

    plane::algorithm::E2eAlgorithm alg;
    std::mutex state_mutex;
    std::string locked_track_id;
    std::string failure_detail;
    std::mutex origin_mutex;
    std::mutex pod_cmd_mutex;
    plane::model::GeoPoint geo_origin;
    bool geo_origin_valid = false;
    std::atomic<bool> active{false};
    std::atomic<bool> callbacks_registered{false};
    std::atomic<bool> completed{false};
    std::atomic<bool> failed{false};
    std::atomic<bool> gaze_released{false};
    std::atomic<bool> auto_track_requested{false};
    bool task_gimbal_started = false;
    bool subscribed = false;
    std::thread worker;
};

E2eController::E2eController(plane::core::EventBus& event_bus, const plane::core::AppConfig& config,
                             plane::flight_control::FlightControlApi& flight_control,
                             plane::state::StateStoreApi& state_store, plane::target::TargetStoreApi& target_store,
                             plane::camera::CameraControlApi* camera_control)
    : impl_(std::make_unique<Impl>(event_bus, config, flight_control, state_store, target_store, camera_control)) {}

E2eController::~E2eController() { stop(); }

void E2eController::start() {
    if (impl_->subscribed) return;
    impl_->event_bus.subscribe<plane::model::GcsTarget>(
        plane::communication::events::kGcsTargetReceived,
        [this](const plane::model::GcsTarget& target) { impl_->on_gcs_target(target); });
    impl_->subscribed = true;
}

bool E2eController::begin(const std::string& requested_track_id, std::string& error) {
    stop();

    const auto init_err = impl_->alg.init(impl_->config.e2e_config_json, impl_->config.e2e_log_dir);
    if (init_err != plane::algorithm::E2eError::Ok) {
        error = std::string("E2E 算法初始化失败: config_json=") + impl_->config.e2e_config_json +
                " error=" + plane::algorithm::e2e_error_name(init_err) + " (" + impl_->alg.last_error() + ")";
        return false;
    }
    impl_->alg.set_vmax(impl_->config.e2e_v_max_m_s);

    {
        std::lock_guard<std::mutex> lock(impl_->origin_mutex);
        impl_->geo_origin_valid = false;
    }
    {
        std::lock_guard<std::mutex> lock(impl_->state_mutex);
        impl_->failure_detail.clear();
        impl_->locked_track_id = requested_track_id;
        if (impl_->config.e2e_guidance_mode != "e2e_check") {
            if (impl_->locked_track_id.empty()) {
                const auto targets = impl_->target_store.gcs_targets();
                if (targets.size() == 1) {
                    impl_->locked_track_id = targets.front().trackId;
                } else if (targets.size() > 1) {
                    error = "E2E targetTrackId 为空且存在多个地面站目标";
                    return false;
                }
            }
            if (!impl_->locked_track_id.empty()) {
                impl_->target_store.lock_required_gcs_target(impl_->locked_track_id);
            }
        }
    }

    impl_->gaze_released.store(false, std::memory_order_release);
    impl_->auto_track_requested.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(impl_->pod_cmd_mutex);
        impl_->task_gimbal_started = false;
    }
    if (const auto own = impl_->flight_control.latest_high_rate_own()) {
        impl_->refresh_origin_if_needed(*own);
        impl_->alg.push_own_state(to_e2e_own(*own));
    }
    impl_->callbacks_registered.store(true, std::memory_order_release);
    if (impl_->camera_control) {
        const bool is_check = (impl_->config.e2e_guidance_mode == "e2e_check");
        if (const auto meas = impl_->camera_control->latest_optical_measurement()) {
            impl_->alg.push_gimbal_state(to_e2e_gimbal(*meas));
        }
        impl_->camera_control->set_optical_measurement_callback(
            [this, is_check](const plane::camera::PodOpticalMeasurement& m) {
                if (impl_->active.load(std::memory_order_acquire)) {
                    if (!is_check && m.tracking) {
                        impl_->release_task_gimbal("tracking_valid");
                    }
                    impl_->alg.push_gimbal_state(to_e2e_gimbal(m));
                }
            });
    }
    impl_->flight_control.set_high_rate_own_callback([this](const plane::flight_control::HighRateOwnTelemetry& own) {
        if (impl_->active.load(std::memory_order_acquire)) {
            impl_->refresh_origin_if_needed(own);
            impl_->alg.push_own_state(to_e2e_own(own));
        }
    });

    impl_->completed.store(false, std::memory_order_release);
    impl_->failed.store(false, std::memory_order_release);
    impl_->active.store(true, std::memory_order_release);
    impl_->worker = std::thread([this]() { impl_->worker_loop(); });
    SPDLOG_INFO(
        "E2E 控制线程启动: guidance_mode={} control_hz={:.1f} v_max_m_s={:.1f} warmup_s={:.2f} "
        "auto_track_distance_m={:.1f} config_json={}",
        impl_->config.e2e_guidance_mode, impl_->config.e2e_control_hz, impl_->config.e2e_v_max_m_s,
        impl_->config.e2e_warmup_s, impl_->config.e2e_auto_track_distance_m, impl_->config.e2e_config_json);
    return true;
}

E2eController::TickResult E2eController::tick(std::string& error) {
    if (impl_->failed.load(std::memory_order_acquire)) {
        std::lock_guard<std::mutex> lock(impl_->state_mutex);
        error = impl_->failure_detail.empty() ? "E2E 闭环失败" : impl_->failure_detail;
        return TickResult::Failure;
    }
    if (impl_->completed.load(std::memory_order_acquire)) {
        return TickResult::Completed;
    }
    if (!impl_->active.load(std::memory_order_acquire)) {
        error = "E2E 控制线程已停止";
        return TickResult::Failure;
    }
    return TickResult::Running;
}

void E2eController::stop() {
    impl_->active.store(false, std::memory_order_release);
    if (impl_->callbacks_registered.exchange(false, std::memory_order_acq_rel)) {
        impl_->flight_control.set_high_rate_own_callback(nullptr);
        if (impl_->camera_control) {
            impl_->camera_control->set_optical_measurement_callback(nullptr);
        }
    }
    if (impl_->camera_control) {
        impl_->release_task_gimbal("任务停止");
        if (impl_->auto_track_requested.exchange(false, std::memory_order_acq_rel)) {
            impl_->camera_control->set_task_auto_lock_enabled(false);
        }
    }
    if (impl_->worker.joinable()) {
        impl_->worker.join();
    }
    impl_->alg.flush_log();
}

}  // namespace plane::task

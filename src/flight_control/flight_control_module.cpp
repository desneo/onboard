#include "flight_control/flight_control_module.h"

#if __has_include(<mavsdk/mavlink_include.hpp>)
#include <mavsdk/mavlink_include.hpp>
#else
#include <mavsdk/mavlink_include.h>
#endif
#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <magic_enum/magic_enum.hpp>
#include <utility>

#include "algorithm/midcourse_alg.h"
#include "core/log_value.h"
#include "core/time_utils.h"
#include "flight_control/attitude_conversion.h"
#include "flight_control/flight_control_events.h"
#include "flight_control/terminal_guidance_diagnostics.h"
#include "flight_control/terminal_guidance_protocol.h"
#include "state/state_events.h"

namespace plane::flight_control {

using plane::core::mono_now_s;
using plane::core::now_ms;
using plane::core::normalize_log_zero;

namespace {

constexpr double kRadToDeg = 57.2957795130823208768;
constexpr double kDistanceSensorFreshS = 0.5;
constexpr double kSerialLowBaudLimitHz = 50.0;
constexpr double kSerialLowBaudPosVelHz = 25.0;

constexpr int kMonitorIntervalMs = 200;
constexpr int kOffboardIntervalMs = 50;
constexpr int kOffboardRestartIntervalMs = 1000;
constexpr int kWaitLogIntervalMs = 5000;
constexpr int kFlightControlParamsRetryIntervalMs = 5000;
constexpr double kLandedStateRateHz = 2.0;
// 场景 02 的机载 MAVLink 链路会按带宽压低遥测速率。
constexpr double kSimLandedStateRateHz = 10.0;
constexpr double kFixedwingMetricsRateHz = 2.0;
constexpr double kDisableStreamRateHz = -1.0;
constexpr float kDisableMessageIntervalUs = -1.0F;
constexpr auto kLandedStateStreamRetryInterval = std::chrono::seconds(5);
constexpr auto kMotionRateRetryInterval = std::chrono::seconds(5);
constexpr double kPi = 3.14159265358979323846;

template <typename Result>
std::string result_text(Result result) {
    return std::string(magic_enum::enum_name(result));
}

/// 以 promise/future 包裹 MAVSDK 异步接口，阻塞直到回调返回真实结果
/// （与 MAVSDK 自身阻塞版实现一致，见官方 action_impl.cpp）。
template <typename Result, typename Register>
Result await_async(Register&& register_callback) {
    std::promise<Result> promise;
    std::future<Result> future = promise.get_future();
    register_callback([&promise](Result result) { promise.set_value(result); });
    return future.get();
}

bool is_flight_output(const mavlink_message_t& message) {
    switch (message.msgid) {
        case MAVLINK_MSG_ID_COMMAND_LONG:
        case MAVLINK_MSG_ID_COMMAND_INT: {
            const auto command = message.msgid == MAVLINK_MSG_ID_COMMAND_LONG
                                     ? mavlink_msg_command_long_get_command(&message)
                                     : mavlink_msg_command_int_get_command(&message);
            switch (command) {
                case MAV_CMD_NAV_TAKEOFF:
                case MAV_CMD_NAV_LAND:
                case MAV_CMD_NAV_RETURN_TO_LAUNCH:
                case MAV_CMD_COMPONENT_ARM_DISARM:
                case MAV_CMD_DO_SET_MODE:
                case MAV_CMD_DO_SET_STANDARD_MODE:
                case MAV_CMD_DO_REPOSITION:
                case MAV_CMD_DO_FLIGHTTERMINATION:
                case MAV_CMD_DO_PAUSE_CONTINUE:
                case MAV_CMD_MISSION_START:
                    return true;
                default:
                    return false;
            }
        }
        case MAVLINK_MSG_ID_SET_MODE:
        case MAVLINK_MSG_ID_MISSION_COUNT:
        case MAVLINK_MSG_ID_MISSION_ITEM:
        case MAVLINK_MSG_ID_MISSION_ITEM_INT:
        case MAVLINK_MSG_ID_MISSION_SET_CURRENT:
        // Takeoff 在切换模式前会先写入 PX4 的起飞高度。
        case MAVLINK_MSG_ID_PARAM_SET:
        case MAVLINK_MSG_ID_PARAM_EXT_SET:
        case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED:
        case MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT:
        case MAVLINK_MSG_ID_SET_ATTITUDE_TARGET:
            return true;
        default:
            return false;
    }
}

const char* terminal_guidance_state_text(TerminalGuidanceState state) {
    switch (state) {
        case TerminalGuidanceState::NotStarted:
            return "NotStarted";
        case TerminalGuidanceState::Striking:
            return "Striking";
        case TerminalGuidanceState::Failed:
            return "Failed";
    }
    return "Unknown";
}

bool is_alert_status_text_type(mavsdk::Telemetry::StatusTextType type) {
    using Type = mavsdk::Telemetry::StatusTextType;
    return type == Type::Warning || type == Type::Error || type == Type::Critical || type == Type::Alert ||
           type == Type::Emergency;
}

bool float_changed(float previous, float current) {
    const bool prev_nan = std::isnan(previous);
    const bool curr_nan = std::isnan(current);
    if (prev_nan || curr_nan) {
        return prev_nan != curr_nan;
    }
    return previous != current;
}

}  // namespace

FlightControlModule::FlightControlModule(plane::core::EventBus& event_bus, const plane::core::AppConfig& config)
    : event_bus_(event_bus), config_(config) {}

FlightControlModule::~FlightControlModule() { stop(); }

std::string FlightControlModule::name() const { return "飞行控制"; }

bool FlightControlModule::init() {
    SPDLOG_INFO("模块初始化完成: {}", name());
    return true;
}

std::string FlightControlModule::connection_url() const {
    if (config_.fc_link_type == "serial") {
        return "serial://" + config_.fc_serial_device + ":" + std::to_string(config_.fc_serial_baud);
    }
    return config_.fc_udp_url;
}

bool FlightControlModule::start() {
    publish_diagnostic(diagnostics_.link(connection_generation_.load(), false));
    // PX4 SITL 将 MAVSDK 的 GroundStation 心跳作为通过 GCS 预检的依据。真实机仍以
    // CompanionComputer 身份接入，避免仿真专用身份进入实机链路。
    const mavsdk::ComponentType component_type =
        config_.is_sim ? mavsdk::ComponentType::GroundStation : mavsdk::ComponentType::CompanionComputer;
    mavsdk_ = std::make_unique<mavsdk::Mavsdk>(mavsdk::Mavsdk::Configuration{component_type});
    mavsdk_->intercept_outgoing_messages_async(
        [this](mavlink_message_t& message) { return allow_outgoing_message(message); });
    SPDLOG_INFO("飞控会话身份: {}{}", config_.is_sim ? "GroundStation" : "CompanionComputer",
                config_.is_sim ? "（仿真提供 GCS 心跳）" : "（实机机载计算机）");
    mavsdk_->set_heartbeat_timeout_s(static_cast<double>(config_.fc_heartbeat_timeout_ms) / 1000.0);

    const std::string url = connection_url();
    const mavsdk::ConnectionResult result = mavsdk_->add_any_connection(url);
    if (result != mavsdk::ConnectionResult::Success) {
        report_command_failed("飞控连接初始化失败: " + url + " (" + result_text(result) + ")");
        return false;
    }
    SPDLOG_INFO("飞控连接参数: url={} fc_heartbeat_timeout_ms={} telemetry_rate_hz={}", url,
                config_.fc_heartbeat_timeout_ms, config_.fc_telemetry_rate_hz);

    running_ = true;
    manual_takeover_thread_ = std::thread([this]() { manual_takeover_loop(); });
    monitor_thread_ = std::thread([this]() { monitor_loop(); });
    offboard_thread_ = std::thread([this]() { offboard_loop(); });
    SPDLOG_INFO("模块启动完成: {}", name());
    return true;
}

void FlightControlModule::stop() {
    if (!running_.exchange(false)) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        control_cv_.notify_all();
    }
    if (manual_takeover_thread_.joinable()) {
        manual_takeover_thread_.join();
    }
    clear_offboard();
    if (offboard_thread_.joinable()) {
        offboard_thread_.join();
    }
    if (monitor_thread_.joinable()) {
        monitor_thread_.join();
    }
    detach_system();
    mavsdk_.reset();
}

void FlightControlModule::release() {}

void FlightControlModule::begin_control(std::uint64_t execution_id) {
    std::lock_guard<std::mutex> lock(control_mutex_);
    execution_id_ = execution_id;
    control_mission_total_ = 0;
    manual_takeover_.start();
}

bool FlightControlModule::end_control(std::uint64_t execution_id, bool acknowledge_takeover) {
    std::unique_lock<std::mutex> lock(control_mutex_);
    control_cv_.wait(lock, [this, execution_id]() {
        return !running_ || execution_id_ != execution_id || control_gate_ != ControlGate::CheckingHold;
    });
    if (execution_id_ != execution_id) {
        return true;
    }
    if (control_gate_ == ControlGate::Takeover && !acknowledge_takeover) {
        return false;
    }
    execution_id_ = 0;
    manual_takeover_.finish();
    takeover_event_.reset();
    control_gate_ = ControlGate::Open;
    return true;
}

bool FlightControlModule::control_can_advance() const { return control_gate_ == ControlGate::Open; }

bool FlightControlModule::wait_for_control(std::string& error) {
    if (control_can_advance()) {
        return true;
    }
    std::unique_lock<std::mutex> lock(control_mutex_);
    control_cv_.wait(lock, [this]() { return !running_ || control_gate_ != ControlGate::CheckingHold; });
    if (control_can_advance()) {
        return true;
    }
    error = "当前执行因飞控模式切换已中止";
    return false;
}

bool FlightControlModule::expect_action(ManualTakeover::Action action, std::string& error, int mission_total) {
    std::unique_lock<std::mutex> lock(control_mutex_);
    control_cv_.wait(lock, [this]() { return !running_ || control_gate_ != ControlGate::CheckingHold; });
    if (!control_can_advance()) {
        error = "当前执行因飞控模式切换已中止";
        return false;
    }
    if (execution_id_ != 0) {
        const auto now = ManualTakeover::Clock::now();
        if (action == ManualTakeover::Action::Mission) {
            mission_requested_at_ = now;
            control_mission_total_ = mission_total;
        }
        manual_takeover_.expect(action, now);
    }
    return true;
}

void FlightControlModule::action_failed(ManualTakeover::Action action) {
    std::lock_guard<std::mutex> lock(control_mutex_);
    manual_takeover_.action_failed(action);
    if (control_gate_ == ControlGate::CheckingHold) {
        apply_takeover_result_locked(manual_takeover_.update(takeover_evidence_locked(), ManualTakeover::Clock::now()));
    }
}

ManualTakeover::Evidence FlightControlModule::takeover_evidence_locked() const {
    std::shared_lock<std::shared_mutex> lock(cache_mutex_);
    return {control_mission_total_ > 0 && cache_.mission_progress_updated >= mission_requested_at_ &&
            cache_.mission_total == control_mission_total_ && cache_.mission_current >= cache_.mission_total};
}

void FlightControlModule::apply_takeover_result_locked(const ManualTakeover::Result& result) {
    if (control_gate_ == ControlGate::Takeover) {
        return;
    }
    if (result.takeover && execution_id_ != 0) {
        control_gate_ = ControlGate::Takeover;
        takeover_event_ = ManualTakeoverEvent{execution_id_, std::string(magic_enum::enum_name(*result.takeover)),
                                             std::string(magic_enum::enum_name(result.previous))};
    } else {
        control_gate_ = result.pending ? ControlGate::CheckingHold : ControlGate::Open;
    }
    control_cv_.notify_all();
}

void FlightControlModule::update_takeover_evidence() {
    if (control_gate_ != ControlGate::CheckingHold) {
        return;
    }
    std::lock_guard<std::mutex> lock(control_mutex_);
    apply_takeover_result_locked(manual_takeover_.update(takeover_evidence_locked(), ManualTakeover::Clock::now()));
}

void FlightControlModule::manual_takeover_loop() {
    std::unique_lock<std::mutex> lock(control_mutex_);
    while (running_) {
        if (takeover_event_) {
            auto event = std::move(*takeover_event_);
            takeover_event_.reset();
            lock.unlock();
            event_bus_.publish(events::kManualTakeover, event);
            lock.lock();
        } else if (const auto deadline = manual_takeover_.deadline();
                   deadline && control_gate_ == ControlGate::CheckingHold) {
            if (control_cv_.wait_until(lock, *deadline) == std::cv_status::timeout) {
                apply_takeover_result_locked(
                    manual_takeover_.update(takeover_evidence_locked(), ManualTakeover::Clock::now()));
            }
        } else {
            control_cv_.wait(lock);
        }
    }
}

void FlightControlModule::monitor_loop() {
    while (running_) {
        std::this_thread::sleep_for(std::chrono::milliseconds(kMonitorIntervalMs));
        const std::vector<std::shared_ptr<mavsdk::System>> systems = mavsdk_->systems();
        if (!system_) {
            for (const auto& candidate : systems) {
                if (candidate->has_autopilot()) {
                    attach_system(candidate);
                    break;
                }
            }
            if (!system_) {
                const std::int64_t now = now_ms();
                if (now - last_wait_log_ms_ >= kWaitLogIntervalMs) {
                    last_wait_log_ms_ = now;
                    SPDLOG_INFO("等待飞控连接: {}", connection_url());
                }
            }
            continue;
        }
        bool found = false;
        for (const auto& candidate : systems) {
            if (candidate.get() == system_.get()) {
                found = true;
                break;
            }
        }
        if (!found) {
            detach_system();
            continue;
        }
        request_landed_state_stream_if_needed();
        request_motion_telemetry_rates_if_needed();
        suppress_raw_unused_streams_if_needed();
        refresh_flight_control_params_cache_if_needed();
    }
}

void FlightControlModule::attach_system(const std::shared_ptr<mavsdk::System>& system) {
    system_ = system;
    const auto generation = ++connection_generation_;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        cache_.position_updated = {};
    }
    // subscribe_is_connected 只保证通知后续变化；接入时系统可能已经连接，
    // 因此必须先同步当前状态，避免 connected_ 永久保留默认 false。
    action_ = std::make_unique<mavsdk::Action>(system_);
    telemetry_ = std::make_unique<mavsdk::Telemetry>(system_);
    mission_ = std::make_unique<mavsdk::Mission>(system_);
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        offboard_ = std::make_unique<mavsdk::Offboard>(system_);
    }
    param_ = std::make_unique<mavsdk::Param>(system_);
    auto self_check_link = std::make_shared<mavsdk::MavlinkPassthrough>(system_);
    const std::uint8_t target_system_id = self_check_link->get_target_sysid();
    const std::uint8_t target_component_id = self_check_link->get_target_compid();
    const std::uint8_t own_system_id = self_check_link->get_our_sysid();
    const std::uint8_t own_component_id = self_check_link->get_our_compid();
    const auto terminal_guidance_handle = self_check_link->subscribe_message(
        MAVLINK_MSG_ID_TUNNEL,
        [this, generation, target_system_id, target_component_id, own_system_id,
         own_component_id](const mavlink_message_t& message) {
            if (message.sysid != target_system_id || message.compid != target_component_id) {
                return;
            }
            mavlink_tunnel_t tunnel{};
            mavlink_msg_tunnel_decode(&message, &tunnel);
            if (tunnel.payload_type != terminal_protocol::kStatusPayloadType) return;

            std::uint64_t observed_link_generation = 0;
            {
                std::unique_lock<std::shared_mutex> lock(cache_mutex_);
                if (!connected_ || connection_generation_ != generation) return;
                observed_link_generation = link_generation_;
            }
            const auto decoded = terminal_protocol::decode_status(message, target_system_id, target_component_id,
                                                                  own_system_id, own_component_id);
            if (!decoded) {
                const auto now = std::chrono::steady_clock::now();
                bool should_log = false;
                {
                    std::unique_lock<std::shared_mutex> lock(cache_mutex_);
                    if (connected_ && connection_generation_ == generation &&
                        link_generation_ == observed_link_generation &&
                        (last_terminal_guidance_invalid_log_ == std::chrono::steady_clock::time_point{} ||
                         now - last_terminal_guidance_invalid_log_ >= std::chrono::seconds(1))) {
                        last_terminal_guidance_invalid_log_ = now;
                        should_log = true;
                    }
                }
                if (should_log) SPDLOG_WARN("忽略非法末制导状态 TUNNEL 报文");
                return;
            }

            TerminalGuidanceStatus status;
            status.ready = decoded->ready;
            status.ready_msg = decoded->ready_msg;
            status.state = decoded->state;
            status.link_generation = observed_link_generation;
            status.received_at = std::chrono::steady_clock::now();
            bool changed = false;
            std::optional<float> relative_altitude_m;
            {
                std::unique_lock<std::shared_mutex> lock(cache_mutex_);
                if (!connected_ || connection_generation_ != generation ||
                    link_generation_ != observed_link_generation) {
                    return;
                }
                changed = !terminal_guidance_status_ || terminal_guidance_status_->ready != status.ready ||
                          terminal_guidance_status_->ready_msg != status.ready_msg ||
                          terminal_guidance_status_->state != status.state;
                terminal_guidance_status_ = status;
                if (cache_.position_updated != std::chrono::steady_clock::time_point{} &&
                    std::isfinite(cache_.relative_altitude_m)) {
                    relative_altitude_m = cache_.relative_altitude_m;
                }
            }
            if (changed) {
                SPDLOG_INFO("末制导状态变化: ready={} ready_msg=0x{:02X} ready_msg翻译=[{}] state={}",
                            status.ready, static_cast<unsigned int>(status.ready_msg),
                            terminal_guidance_ready_msg_text(status.ready_msg, relative_altitude_m),
                            terminal_guidance_state_text(status.state));
                const auto unknown_bits = static_cast<std::uint8_t>(status.ready_msg & ~kTerminalGuidanceReadyMask);
                if (unknown_bits != 0) {
                    SPDLOG_WARN("末制导 ready_msg 含未定义高位: ready_msg=0x{:02X} 未定义位掩码=0x{:02X}",
                                static_cast<unsigned int>(status.ready_msg),
                                static_cast<unsigned int>(unknown_bits));
                }
                const bool all_conditions_ready =
                    (status.ready_msg & kTerminalGuidanceReadyMask) == kTerminalGuidanceReadyMask;
                if (status.state == TerminalGuidanceState::NotStarted && status.ready != all_conditions_ready) {
                    SPDLOG_WARN("末制导 ready 与 ready_msg 不一致: ready={} ready_msg=0x{:02X}", status.ready,
                                static_cast<unsigned int>(status.ready_msg));
                }
            }
        });
    const bool connected = system_->is_connected();
    std::optional<plane::model::Alert> link_alert;
    plane::model::VehicleState monitor_snapshot;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        self_check_link_ = std::move(self_check_link);
        terminal_guidance_message_handle_ = terminal_guidance_handle;
        terminal_guidance_status_.reset();
        link_alert = update_link_state_locked(connected);
        monitor_snapshot = build_own_state_locked();
    }
    event_bus_.publish(plane::state::events::kOwnStateChanged, monitor_snapshot);
    publish_diagnostic(link_alert);

    telemetry_->subscribe_status_text([this, generation](mavsdk::Telemetry::StatusText value) {
        const std::string type_name(magic_enum::enum_name(value.type));
        std::optional<plane::model::Alert> diagnostic;
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            if (!connected_ || connection_generation_ != generation) return;
            if (is_alert_status_text_type(value.type) && !value.text.empty()) {
                cache_.last_alert_status_text_type = type_name;
                cache_.last_alert_status_text = value.text;
                cache_.last_alert_status_text_ms = now_ms();
            }
            diagnostic = diagnostics_.status_text(generation, type_name, value.text);
        }
        SPDLOG_INFO("飞控 STATUSTEXT：type={} text={}", type_name, value.text);
        publish_diagnostic(diagnostic);
    });
    telemetry_->subscribe_position([this, generation](mavsdk::Telemetry::Position value) {
        if (connection_generation_ != generation) {
            return;
        }
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            if (connection_generation_ != generation) {
                return;
            }
            cache_.latitude_deg = value.latitude_deg;
            cache_.longitude_deg = value.longitude_deg;
            cache_.relative_altitude_m = value.relative_altitude_m;
            cache_.absolute_altitude_m = value.absolute_altitude_m;
            cache_.position_updated = ManualTakeover::Clock::now();
        }
        if (std::isfinite(value.relative_altitude_m)) {
            std::lock_guard<std::mutex> hlock(high_rate_mutex_);
            relative_altitude_m_ = value.relative_altitude_m;
            relative_altitude_valid_ = true;
        }
        update_takeover_evidence();
    });
    telemetry_->subscribe_home([this, generation](const auto& value) {
        if (connection_generation_ != generation) {
            return;
        }
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (connection_generation_ != generation) {
            return;
        }
        cache_.home_latitude_deg = value.latitude_deg;
        cache_.home_longitude_deg = value.longitude_deg;
        cache_.home_relative_altitude_m = value.relative_altitude_m;
        cache_.home_absolute_altitude_m = value.absolute_altitude_m;
    });
    telemetry_->subscribe_attitude_euler([this, generation](mavsdk::Telemetry::EulerAngle value) {
        if (connection_generation_ != generation) {
            return;
        }
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (connection_generation_ != generation) {
            return;
        }
        cache_.roll_deg = value.roll_deg;
        cache_.pitch_deg = value.pitch_deg;
        cache_.yaw_deg = value.yaw_deg;
    });
    telemetry_->subscribe_velocity_ned([this, generation](mavsdk::Telemetry::VelocityNed value) {
        if (connection_generation_ != generation) {
            return;
        }
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (connection_generation_ != generation) {
            return;
        }
        cache_.vn_m_s = value.north_m_s;
        cache_.ve_m_s = value.east_m_s;
        cache_.vd_m_s = value.down_m_s;
    });
    telemetry_->subscribe_attitude_quaternion([this, generation](mavsdk::Telemetry::Quaternion value) {
        if (connection_generation_ != generation) return;
        if (!std::isfinite(value.w) || !std::isfinite(value.x) || !std::isfinite(value.y) ||
            !std::isfinite(value.z)) {
            return;
        }
        HighRateOwnTelemetry snap;
        HighRateOwnCallback cb;
        {
            std::lock_guard<std::mutex> lock(high_rate_mutex_);
            high_rate_cache_.quaternion_wxyz[0] = value.w;
            high_rate_cache_.quaternion_wxyz[1] = value.x;
            high_rate_cache_.quaternion_wxyz[2] = value.y;
            high_rate_cache_.quaternion_wxyz[3] = value.z;
            high_rate_cache_.attitude_valid = true;
            high_rate_cache_.receive_time_s = mono_now_s();
            if (distance_sensor_valid_ &&
                (high_rate_cache_.receive_time_s - distance_sensor_time_s_) <= kDistanceSensorFreshS) {
                high_rate_cache_.agl_m = distance_sensor_m_;
                high_rate_cache_.agl_valid = true;
            } else if (relative_altitude_valid_) {
                high_rate_cache_.agl_m = relative_altitude_m_;
                high_rate_cache_.agl_valid = true;
            } else if (high_rate_cache_.local_position_valid) {
                high_rate_cache_.agl_m = -high_rate_cache_.position_ned_m[2];
                high_rate_cache_.agl_valid = true;
            }
            snap = high_rate_cache_;
            cb = high_rate_own_cb_;
        }
        if (cb) {
            cb(snap);
        }
    });
    telemetry_->subscribe_attitude_angular_velocity_body(
        [this, generation](mavsdk::Telemetry::AngularVelocityBody value) {
            if (connection_generation_ != generation) return;
            if (!std::isfinite(value.roll_rad_s) || !std::isfinite(value.pitch_rad_s) ||
                !std::isfinite(value.yaw_rad_s)) {
                return;
            }
            std::lock_guard<std::mutex> lock(high_rate_mutex_);
            high_rate_cache_.body_rate_frd_rad_s[0] = value.roll_rad_s;
            high_rate_cache_.body_rate_frd_rad_s[1] = value.pitch_rad_s;
            high_rate_cache_.body_rate_frd_rad_s[2] = value.yaw_rad_s;
            high_rate_cache_.body_rate_valid = true;
        });
    telemetry_->subscribe_position_velocity_ned([this, generation](mavsdk::Telemetry::PositionVelocityNed value) {
        if (connection_generation_ != generation) return;
        if (!std::isfinite(value.position.north_m) || !std::isfinite(value.position.east_m) ||
            !std::isfinite(value.position.down_m) || !std::isfinite(value.velocity.north_m_s) ||
            !std::isfinite(value.velocity.east_m_s) || !std::isfinite(value.velocity.down_m_s)) {
            return;
        }
        std::lock_guard<std::mutex> lock(high_rate_mutex_);
        high_rate_cache_.position_ned_m[0] = value.position.north_m;
        high_rate_cache_.position_ned_m[1] = value.position.east_m;
        high_rate_cache_.position_ned_m[2] = value.position.down_m;
        high_rate_cache_.velocity_ned_m_s[0] = value.velocity.north_m_s;
        high_rate_cache_.velocity_ned_m_s[1] = value.velocity.east_m_s;
        high_rate_cache_.velocity_ned_m_s[2] = value.velocity.down_m_s;
        high_rate_cache_.local_position_valid = true;
        high_rate_cache_.receive_time_s = mono_now_s();
    });
    telemetry_->subscribe_distance_sensor([this, generation](mavsdk::Telemetry::DistanceSensor value) {
        if (connection_generation_ != generation) return;
        if (!std::isfinite(value.current_distance_m) || value.current_distance_m < 0.0F) {
            return;
        }
        if (std::isfinite(value.maximum_distance_m) && value.maximum_distance_m > 0.0F &&
            value.current_distance_m > value.maximum_distance_m) {
            return;
        }
        std::lock_guard<std::mutex> lock(high_rate_mutex_);
        distance_sensor_m_ = value.current_distance_m;
        distance_sensor_time_s_ = mono_now_s();
        distance_sensor_valid_ = true;
    });
    telemetry_->subscribe_fixedwing_metrics([this, generation](mavsdk::Telemetry::FixedwingMetrics value) {
        if (connection_generation_ != generation) {
            return;
        }
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (connection_generation_ != generation) {
            return;
        }
        cache_.airspeed_m_s = value.airspeed_m_s;
    });
    telemetry_->subscribe_battery([this, generation](mavsdk::Telemetry::Battery value) {
        if (connection_generation_ != generation) {
            return;
        }
        std::optional<plane::model::VehicleState> monitor_snapshot;
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            if (connection_generation_ != generation) {
                return;
            }
            const bool changed = float_changed(cache_.voltage_v, value.voltage_v);
            cache_.voltage_v = value.voltage_v;
            if (changed) {
                monitor_snapshot = build_own_state_locked();
            }
        }
        if (monitor_snapshot) {
            event_bus_.publish(plane::state::events::kOwnStateChanged, *monitor_snapshot);
        }
    });
    telemetry_->subscribe_flight_mode([this, generation](mavsdk::Telemetry::FlightMode value) {
        mavsdk::Telemetry::FlightMode previous;
        std::optional<plane::model::Alert> diagnostic;
        {
            std::lock_guard<std::mutex> lock(control_mutex_);
            if (!connected_ || connection_generation_ != generation) {
                return;
            }
            const auto now = ManualTakeover::Clock::now();
            {
                std::unique_lock<std::shared_mutex> cache_lock(cache_mutex_);
                previous = cache_.flight_mode;
                cache_.flight_mode = value;
                cache_.mode_updated = now;
                diagnostic = diagnostics_.flight_mode(generation, std::string(magic_enum::enum_name(value)));
            }
            apply_takeover_result_locked(manual_takeover_.observe(value, takeover_evidence_locked(), now));
        }
        if (value != previous) {
            SPDLOG_INFO("飞控飞行模式变化: previous={} value={}", magic_enum::enum_name(previous),
                        magic_enum::enum_name(value));
        }
        publish_diagnostic(diagnostic);
    });
    telemetry_->subscribe_armed([this, generation](bool value) {
        std::optional<plane::model::Alert> diagnostic;
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            if (!connected_ || connection_generation_ != generation) {
                return;
            }
            cache_.armed = value;
            cache_.armed_updated = ManualTakeover::Clock::now();
            diagnostic = diagnostics_.armed(generation, value);
        }
        publish_diagnostic(diagnostic);
    });
    telemetry_->subscribe_landed_state([this, generation](mavsdk::Telemetry::LandedState value) {
        mavsdk::Telemetry::LandedState previous;
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            if (!connected_ || connection_generation_ != generation) {
                return;
            }
            previous = cache_.landed_state;
            cache_.landed_state = value;
            cache_.ground_updated = ManualTakeover::Clock::now();
        }
        if (value != previous) {
            SPDLOG_INFO("飞控着地状态变化：landed_state={}", magic_enum::enum_name(value));
        }
        update_takeover_evidence();
    });
    telemetry_->subscribe_in_air([this, generation](bool value) {
        if (connection_generation_ != generation) {
            return;
        }
        std::optional<plane::model::Alert> diagnostic;
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            if (!connected_ || connection_generation_ != generation) {
                return;
            }
            cache_.in_air = value;
            diagnostic = diagnostics_.inair(generation, value);
        }
        publish_diagnostic(diagnostic);
        update_takeover_evidence();
    });
    mission_->subscribe_mission_progress([this, generation](mavsdk::Mission::MissionProgress value) {
        if (connection_generation_ != generation) {
            return;
        }
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            cache_.mission_current = value.current;
            cache_.mission_total = value.total;
            cache_.mission_progress_updated = ManualTakeover::Clock::now();
        }
        SPDLOG_INFO("飞控航点进度更新：current={} total={}", value.current, value.total);
        update_takeover_evidence();
    });
    system_->subscribe_is_connected([this, generation](bool connected) {
        std::optional<plane::model::Alert> link_alert;
        plane::model::VehicleState monitor_snapshot;
        {
            std::lock_guard<std::mutex> lock(control_mutex_);
            if (connection_generation_ != generation) {
                return;
            }
            {
                std::unique_lock<std::shared_mutex> cache_lock(cache_mutex_);
                link_alert = update_link_state_locked(connected);
                if (!connected) {
                    cache_.position_updated = {};
                    cache_.mission_progress_updated = {};
                }
                monitor_snapshot = build_own_state_locked();
            }
            if (!connected) {
                if (const auto deadline = manual_takeover_.deadline()) {
                    apply_takeover_result_locked(manual_takeover_.update({}, *deadline));
                }
            }
            manual_takeover_.reset_link();
            apply_takeover_result_locked({});
        }
        event_bus_.publish(plane::state::events::kOwnStateChanged, monitor_snapshot);
        publish_diagnostic(link_alert);
        if (!connected) {
            invalidate_flight_control_params_cache("飞控连接中断");
        } else {
            std::lock_guard<std::mutex> lock(flight_control_params_mutex_);
            last_flight_control_params_attempt_ms_ = 0;
        }
        SPDLOG_INFO("飞控连接{}", connected ? "建立" : "异常");
    });

    SPDLOG_INFO("飞控系统已接入: system_id={} connected={}", system_->get_system_id(), connected_ ? "true" : "false");
    SPDLOG_INFO("末制导状态订阅已建立: payload_type={}", terminal_protocol::kStatusPayloadType);
    request_landed_state_stream_if_needed();
    request_motion_telemetry_rates_if_needed();
    refresh_flight_control_params_cache_if_needed();
}

void FlightControlModule::detach_system() {
    std::shared_ptr<mavsdk::MavlinkPassthrough> self_check_link;
    mavsdk::MavlinkPassthrough::MessageHandle terminal_guidance_handle;
    std::optional<plane::model::Alert> link_alert;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        ++connection_generation_;
        {
            std::unique_lock<std::shared_mutex> cache_lock(cache_mutex_);
            link_alert = update_link_state_locked(false);
            self_check_link = std::move(self_check_link_);
            terminal_guidance_handle = terminal_guidance_message_handle_;
            terminal_guidance_message_handle_ = {};
            terminal_guidance_status_.reset();
        }
        if (const auto deadline = manual_takeover_.deadline()) {
            apply_takeover_result_locked(manual_takeover_.update({}, *deadline));
        }
        manual_takeover_.reset_link();
        apply_takeover_result_locked({});
    }
    publish_diagnostic(link_alert);
    if (self_check_link && terminal_guidance_handle.valid()) {
        self_check_link->unsubscribe_message(MAVLINK_MSG_ID_TUNNEL, terminal_guidance_handle);
    }
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        offboard_active_ = false;
        offboard_handover_ = false;
        offboard_setpoint_kind_ = OffboardSetpointKind::None;
        acceleration_setpoint_.reset();
        last_offboard_start_ms_ = 0;
        offboard_.reset();
    }
    invalidate_flight_control_params_cache("飞控系统已移除");
    plane::model::VehicleState monitor_snapshot;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        cache_.armed = false;
        cache_.in_air = false;
        cache_.mission_current = 0;
        cache_.mission_total = 0;
        cache_.position_updated = {};
        cache_.mission_progress_updated = {};
        cache_.last_alert_status_text_type.clear();
        cache_.last_alert_status_text.clear();
        cache_.last_alert_status_text_ms = 0;
        monitor_snapshot = build_own_state_locked();
    }
    {
        std::lock_guard<std::mutex> hlock(high_rate_mutex_);
        high_rate_cache_ = {};
        distance_sensor_m_ = 0.0;
        distance_sensor_time_s_ = -1.0;
        distance_sensor_valid_ = false;
        relative_altitude_m_ = 0.0;
        relative_altitude_valid_ = false;
    }
    event_bus_.publish(plane::state::events::kOwnStateChanged, monitor_snapshot);
    mission_.reset();
    param_.reset();
    telemetry_.reset();
    action_.reset();
    if (system_) {
        SPDLOG_INFO("飞控系统已移除");
        system_.reset();
    }
}

std::optional<plane::model::Alert> FlightControlModule::update_link_state_locked(bool connected) {
    auto diagnostic = diagnostics_.link(connection_generation_.load(), connected);
    if (connected_ == connected) {
        return diagnostic;
    }
    connected_ = connected;
    if (!connected) {
        terminal_guidance_status_.reset();
    }
    ++link_generation_;
    cache_.landed_state = mavsdk::Telemetry::LandedState::Unknown;
    cache_.armed_updated = {};
    cache_.ground_updated = {};
    cache_.mode_updated = {};
    cache_.last_alert_status_text_type.clear();
    cache_.last_alert_status_text.clear();
    cache_.last_alert_status_text_ms = 0;
    last_landed_state_stream_request_ = {};
    last_motion_rate_request_ = {};
    position_rate_configured_ = false;
    attitude_rate_configured_ = false;
    motion_rates_logged_ = false;
    telemetry_unused_rates_requested_ = false;
    pending_telemetry_rate_requests_ = 0;
    raw_unused_streams_suppressed_ = false;
    return diagnostic;
}

void FlightControlModule::request_landed_state_stream_if_needed() {
    if (!telemetry_) {
        return;
    }
    const auto now = ManualTakeover::Clock::now();
    std::uint64_t generation = 0;
    std::uint64_t link_gen = 0;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (!connected_ || self_check_action_) {
            return;
        }
        if (last_landed_state_stream_request_ != ManualTakeover::Clock::time_point{} &&
            (self_check_telemetry_fresh(cache_.ground_updated, now) ||
             now - last_landed_state_stream_request_ < kLandedStateStreamRetryInterval)) {
            return;
        }
        last_landed_state_stream_request_ = now;
        generation = connection_generation_.load();
        link_gen = link_generation_;
        ++pending_telemetry_rate_requests_;
    }
    const double rate_hz = config_.is_sim ? kSimLandedStateRateHz : kLandedStateRateHz;
    telemetry_->set_rate_landed_state_async(
        rate_hz, [this, generation, link_gen](mavsdk::Telemetry::Result result) {
            if (!running_) {
                return;
            }
            {
                std::unique_lock<std::shared_mutex> lock(cache_mutex_);
                if (connection_generation_ == generation && link_generation_ == link_gen &&
                    pending_telemetry_rate_requests_ > 0) {
                    --pending_telemetry_rate_requests_;
                }
            }
            if (result != mavsdk::Telemetry::Result::Success) {
                SPDLOG_WARN("请求飞控着地遥测失败（{}）", result_text(result));
            }
        });
}

void FlightControlModule::request_motion_telemetry_rates_if_needed() {
    if (!telemetry_) {
        return;
    }
    const bool e2e_high_rate_mode =
        (config_.e2e_guidance_mode == "e2e" || config_.e2e_guidance_mode == "e2e_check");
    const auto now = ManualTakeover::Clock::now();
    std::uint64_t generation = 0;
    std::uint64_t link_gen = 0;
    bool need_position = false;
    bool need_attitude = false;
    bool need_unused_suppression = false;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (!connected_ || self_check_action_) {
            return;
        }
        need_position = !position_rate_configured_;
        need_attitude = !attitude_rate_configured_;
        need_unused_suppression = !telemetry_unused_rates_requested_;
        if (!need_position && !need_attitude && !need_unused_suppression) {
            return;
        }
        if (!need_unused_suppression && last_motion_rate_request_ != ManualTakeover::Clock::time_point{} &&
            now - last_motion_rate_request_ < kMotionRateRetryInterval) {
            return;
        }
        if ((need_position || need_attitude) && last_motion_rate_request_ != ManualTakeover::Clock::time_point{} &&
            now - last_motion_rate_request_ < kMotionRateRetryInterval) {
            need_position = false;
            need_attitude = false;
            if (!need_unused_suppression) {
                return;
            }
        }
        if (need_position || need_attitude) {
            last_motion_rate_request_ = now;
        }
        if (need_unused_suppression) {
            telemetry_unused_rates_requested_ = true;
        }
        generation = connection_generation_.load();
        link_gen = link_generation_;
        pending_telemetry_rate_requests_ += static_cast<std::size_t>(need_position) +
                                            static_cast<std::size_t>(need_attitude) +
                                            (need_unused_suppression ? (e2e_high_rate_mode ? 11U : 10U) : 0U);
    }

    const int configured_rate_hz = config_.fc_telemetry_rate_hz > 0 ? config_.fc_telemetry_rate_hz : 30;
    const double rate_hz = static_cast<double>(configured_rate_hz);
    auto make_motion_callback = [this, generation, link_gen, configured_rate_hz](const char* stream_name,
                                                                                 bool FlightControlModule::*flag) {
        return [this, generation, link_gen, configured_rate_hz, stream_name, flag](mavsdk::Telemetry::Result result) {
            if (!running_) {
                return;
            }
            bool all_configured = false;
            {
                std::unique_lock<std::shared_mutex> lock(cache_mutex_);
                if (connection_generation_ != generation || link_generation_ != link_gen) {
                    return;
                }
                if (pending_telemetry_rate_requests_ > 0) {
                    --pending_telemetry_rate_requests_;
                }
                if (result == mavsdk::Telemetry::Result::Success && connected_) {
                    this->*flag = true;
                    if (position_rate_configured_ && attitude_rate_configured_ && !motion_rates_logged_) {
                        motion_rates_logged_ = true;
                        all_configured = true;
                    }
                }
            }
            if (result != mavsdk::Telemetry::Result::Success) {
                SPDLOG_WARN("请求飞控 {} 遥测速率失败: telemetry_rate_hz={} ({})", stream_name, configured_rate_hz,
                            result_text(result));
                return;
            }
            if (all_configured) {
                SPDLOG_INFO("飞控运动遥测速率已设置: telemetry_rate_hz={} (position, velocity_ned, attitude_euler)",
                            configured_rate_hz);
            }
        };
    };

    // MAVSDK 的 subscribe_position 与 subscribe_velocity_ned 均由 GLOBAL_POSITION_INT (33) 解码，
    // 仅请求一次 set_rate_position_async 即可同时驱动位置与速度遥测。
    if (need_position) {
        telemetry_->set_rate_position_async(
            rate_hz, make_motion_callback("position", &FlightControlModule::position_rate_configured_));
    }
    if (need_attitude) {
        telemetry_->set_rate_attitude_euler_async(
            rate_hz, make_motion_callback("attitude_euler", &FlightControlModule::attitude_rate_configured_));
    }

    if (!need_unused_suppression) {
        return;
    }

    auto make_aux_callback = [this, generation, link_gen](const char* stream_name) {
        return [this, generation, link_gen, stream_name](mavsdk::Telemetry::Result result) {
            if (!running_) {
                return;
            }
            {
                std::unique_lock<std::shared_mutex> lock(cache_mutex_);
                if (connection_generation_ == generation && link_generation_ == link_gen &&
                    pending_telemetry_rate_requests_ > 0) {
                    --pending_telemetry_rate_requests_;
                }
            }
            if (result != mavsdk::Telemetry::Result::Success) {
                SPDLOG_DEBUG("裁剪飞控机载链路遥测流未生效: stream={} ({})", stream_name, result_text(result));
            }
        };
    };

    telemetry_->set_rate_fixedwing_metrics_async(kFixedwingMetricsRateHz, make_aux_callback("VFR_HUD"));
    telemetry_->set_rate_imu_async(kDisableStreamRateHz, make_aux_callback("HIGHRES_IMU"));
    if (e2e_high_rate_mode) {
        double att_hz = config_.fc_attitude_rate_hz;
        double pos_hz = config_.fc_pos_vel_rate_hz;
        if (config_.fc_link_type == "serial" && config_.fc_serial_baud > 0 && config_.fc_serial_baud <= 115200) {
            const double clamped_att = std::min(att_hz, kSerialLowBaudLimitHz);
            const double clamped_pos = std::min(pos_hz, kSerialLowBaudPosVelHz);
            SPDLOG_WARN(
                "检测到低速串口飞控链路，自动限制高频遥测速率: fc_serial_baud={} "
                "attitude_rate_hz={:.1f}->{:.1f} pos_vel_rate_hz={:.1f}->{:.1f}",
                config_.fc_serial_baud, att_hz, clamped_att, pos_hz, clamped_pos);
            att_hz = clamped_att;
            pos_hz = clamped_pos;
        }
        telemetry_->set_rate_attitude_quaternion_async(att_hz, make_aux_callback("ATTITUDE_QUATERNION"));
        telemetry_->set_rate_position_velocity_ned_async(pos_hz, make_aux_callback("LOCAL_POSITION_NED"));
        telemetry_->set_rate_distance_sensor_async(std::min(pos_hz, 60.0), make_aux_callback("DISTANCE_SENSOR"));
    } else {
        telemetry_->set_rate_attitude_quaternion_async(kDisableStreamRateHz, make_aux_callback("ATTITUDE_QUATERNION"));
        telemetry_->set_rate_position_velocity_ned_async(kDisableStreamRateHz, make_aux_callback("LOCAL_POSITION_NED"));
    }
    telemetry_->set_rate_odometry_async(kDisableStreamRateHz, make_aux_callback("ODOMETRY"));
    telemetry_->set_rate_altitude_async(kDisableStreamRateHz, make_aux_callback("ALTITUDE"));
    telemetry_->set_rate_scaled_imu_async(kDisableStreamRateHz, make_aux_callback("SCALED_IMU"));
    telemetry_->set_rate_raw_imu_async(kDisableStreamRateHz, make_aux_callback("RAW_IMU"));
    telemetry_->set_rate_actuator_control_target_async(kDisableStreamRateHz,
                                                       make_aux_callback("ACTUATOR_CONTROL_TARGET"));
    telemetry_->set_rate_actuator_output_status_async(kDisableStreamRateHz,
                                                      make_aux_callback("ACTUATOR_OUTPUT_STATUS"));
}

void FlightControlModule::suppress_raw_unused_streams_if_needed() {
    std::shared_ptr<mavsdk::MavlinkPassthrough> link;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (!connected_ || self_check_action_ || !self_check_link_ || raw_unused_streams_suppressed_ ||
            !position_rate_configured_ || !attitude_rate_configured_ || !telemetry_unused_rates_requested_ ||
            pending_telemetry_rate_requests_ != 0) {
            return;
        }
        raw_unused_streams_suppressed_ = true;
        link = self_check_link_;
    }

    // GPS_RAW_INT (24) 在 MAVSDK TelemetryImpl 内与 _gps_info_rate_hz (默认 0.0) 取 std::max，
    // 经 set_rate_raw_gps_async(-1.0) 会被夹断为 0.0（恢复默认速率），因此直接通过原生指令停发。
    static constexpr std::array<std::uint16_t, 7> kSuppressedMsgIds = {
        MAVLINK_MSG_ID_GPS_RAW_INT,
        MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,
        MAVLINK_MSG_ID_ATTITUDE_TARGET,
        MAVLINK_MSG_ID_POSITION_TARGET_LOCAL_NED,
        MAVLINK_MSG_ID_POSITION_TARGET_GLOBAL_INT,
        MAVLINK_MSG_ID_ESC_INFO,
        MAVLINK_MSG_ID_ESC_STATUS,
    };

    const std::uint8_t target_system_id = link->get_target_sysid();
    const std::uint8_t target_component_id = link->get_target_compid();
    for (const std::uint16_t msgid : kSuppressedMsgIds) {
        const auto result = link->queue_message(
            [target_system_id, target_component_id, msgid](MavlinkAddress address, std::uint8_t channel) {
                mavlink_message_t message{};
                mavlink_msg_command_long_pack_chan(address.system_id, address.component_id, channel, &message,
                                                   target_system_id, target_component_id,
                                                   MAV_CMD_SET_MESSAGE_INTERVAL, 0, static_cast<float>(msgid),
                                                   kDisableMessageIntervalUs, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
                return message;
            });
        if (result != mavsdk::MavlinkPassthrough::Result::Success) {
            SPDLOG_DEBUG("发送飞控机载链路遥测停发报文失败: msgid={} ({})", msgid, result_text(result));
        }
    }
    SPDLOG_INFO("飞控机载链路冗余高频遥测流裁剪已下发");
}

void FlightControlModule::invalidate_flight_control_params_cache(const std::string& reason) {
    std::lock_guard<std::mutex> lock(flight_control_params_mutex_);
    flight_control_params_ready_ = false;
    flight_control_params_error_ = reason;
    last_flight_control_params_attempt_ms_ = 0;
}

void FlightControlModule::refresh_flight_control_params_cache_if_needed() {
    if (!connected_ || !param_) {
        return;
    }
    const std::int64_t now = now_ms();
    {
        std::lock_guard<std::mutex> lock(flight_control_params_mutex_);
        if (flight_control_params_ready_ ||
            (last_flight_control_params_attempt_ms_ > 0 &&
             now - last_flight_control_params_attempt_ms_ < kFlightControlParamsRetryIntervalMs)) {
            return;
        }
        last_flight_control_params_attempt_ms_ = now;
    }

    std::string error;
    auto read_positive = [this, &error](const char* name, double& out) {
        const auto [result, value] = param_->get_param_float(name);
        if (result != mavsdk::Param::Result::Success) {
            error = std::string("读取 PX4 参数失败: ") + name + " (" + result_text(result) + ")";
            return false;
        }
        if (!std::isfinite(value) || value <= 0.0F) {
            error = std::string("PX4 参数必须为有限正数: ") + name;
            return false;
        }
        out = value;
        return true;
    };

    FlightControlParams value;
    bool ok = read_positive("MPC_XY_VEL_MAX", value.mpc_xy_vel_max) &&
              read_positive("MPC_Z_VEL_MAX_UP", value.mpc_z_vel_max_up) &&
              read_positive("MPC_Z_VEL_MAX_DN", value.mpc_z_vel_max_dn) &&
              read_positive("MPC_ACC_HOR_MAX", value.mpc_acc_hor_max);
    if (ok) {
        const auto [thr_res, thr_val] = param_->get_param_float("MPC_THR_HOVER");
        if (thr_res == mavsdk::Param::Result::Success && std::isfinite(thr_val) && thr_val > 0.01F && thr_val < 0.99F) {
            value.mpc_thr_hover = thr_val;
            value.mpc_thr_hover_valid = true;
            std::lock_guard<std::mutex> hlock(high_rate_mutex_);
            high_rate_cache_.hover_thrust = thr_val;
            high_rate_cache_.hover_thrust_valid = true;
        }
    }
    if (ok && !connected_) {
        ok = false;
        error = "读取 PX4 参数期间飞控连接中断";
    }
    {
        std::lock_guard<std::mutex> lock(flight_control_params_mutex_);
        if (ok) {
            flight_control_params_cache_ = value;
            flight_control_params_ready_ = true;
            flight_control_params_error_.clear();
        } else {
            flight_control_params_ready_ = false;
            flight_control_params_error_ = error;
        }
    }
    if (!ok) {
        SPDLOG_WARN("飞控系统参数缓存失败，{} 毫秒后重试: {}", kFlightControlParamsRetryIntervalMs, error);
        return;
    }
    SPDLOG_INFO(
        "飞控系统参数已缓存: MPC_XY_VEL_MAX={:.2f} MPC_Z_VEL_MAX_UP={:.2f} "
        "MPC_Z_VEL_MAX_DN={:.2f} MPC_ACC_HOR_MAX={:.2f}",
        value.mpc_xy_vel_max, value.mpc_z_vel_max_up, value.mpc_z_vel_max_dn, value.mpc_acc_hor_max);
}

plane::model::VehicleState FlightControlModule::build_own_state_locked() const {
    plane::model::VehicleState state;
    state.planeId = config_.plane_id;
    state.geoPos.latitude = cache_.latitude_deg;
    state.geoPos.longitude = cache_.longitude_deg;
    state.geoPos.height = cache_.relative_altitude_m;
    state.geoPos.altitude = cache_.absolute_altitude_m;
    state.startPos.latitude = cache_.home_latitude_deg;
    state.startPos.longitude = cache_.home_longitude_deg;
    state.startPos.height = cache_.home_relative_altitude_m;
    state.startPos.altitude = cache_.home_absolute_altitude_m;
    state.roll_deg = cache_.roll_deg;
    state.pitch_deg = cache_.pitch_deg;
    state.yaw_deg = cache_.yaw_deg;
    state.vn_m_s = cache_.vn_m_s;
    state.ve_m_s = cache_.ve_m_s;
    state.vd_m_s = cache_.vd_m_s;
    state.airspeed_m_s = cache_.airspeed_m_s;
    state.voltage_v = cache_.voltage_v;
    state.flightMode = std::string(magic_enum::enum_name(cache_.flight_mode));
    state.fcLinkState = connected_ ? "connected" : "disconnected";
    state.inair = cache_.in_air;
    return state;
}

plane::model::VehicleState FlightControlModule::own_state() const {
    std::shared_lock<std::shared_mutex> lock(cache_mutex_);
    return build_own_state_locked();
}

void FlightControlModule::offboard_loop() {
    while (running_) {
        std::this_thread::sleep_for(std::chrono::milliseconds(kOffboardIntervalMs));
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        if (offboard_active_ && offboard_ && control_can_advance()) {
            if (offboard_setpoint_kind_ == OffboardSetpointKind::VelocityNed) {
                report_offboard_result("Offboard 速度", send_velocity_setpoint_locked());
            } else if (offboard_setpoint_kind_ == OffboardSetpointKind::Attitude) {
                report_offboard_result("Offboard Attitude", offboard_->set_attitude(attitude_setpoint_));
            } else if (offboard_setpoint_kind_ == OffboardSetpointKind::AttitudeRate) {
                report_offboard_result("Offboard AttitudeRate", offboard_->set_attitude_rate(attitude_rate_setpoint_));
            }
        }
    }
}

bool FlightControlModule::ensure_connected(std::string& error, const std::string& operation) {
    if (!wait_for_control(error)) {
        return false;
    }
    if (!system_ || !action_ || !connected_) {
        error = "飞控未连接";
        report_command_failed("下发飞控" + operation + " 失败: " + error);
        return false;
    }
    return true;
}

namespace {

/// 执行一次 Action 异步调用并返回真实结果。
template <typename Register>
mavsdk::Action::Result await_action(Register&& register_callback) {
    return await_async<mavsdk::Action::Result>(std::forward<Register>(register_callback));
}

}  // namespace

bool FlightControlModule::arm(std::string& error) {
    if (!ensure_connected(error, "Arm")) {
        return false;
    }
    report_command_started("Arm");
    const auto result = await_action([this](mavsdk::Action::ResultCallback cb) { action_->arm_async(std::move(cb)); });
    if (result != mavsdk::Action::Result::Success) {
        error = "下发飞控Arm 失败: " + result_text(result);
        report_command_failed(error);
        return false;
    }
    SPDLOG_INFO("下发飞控指令成功: 解锁（Arm）");
    return true;
}

bool FlightControlModule::disarm(std::string& error) {
    if (!ensure_connected(error, "Disarm")) {
        return false;
    }
    report_command_started("Disarm");
    const auto result =
        await_action([this](mavsdk::Action::ResultCallback cb) { action_->disarm_async(std::move(cb)); });
    if (result != mavsdk::Action::Result::Success) {
        error = "下发飞控Disarm 失败: " + result_text(result);
        report_command_failed(error);
        return false;
    }
    SPDLOG_INFO("下发飞控指令成功: 上锁（Disarm）");
    return true;
}

SelfCheckArmResult FlightControlModule::self_check_arm(const FlightStatus& expected, const std::atomic<bool>* active,
                                                     std::string& error) {
    return run_self_check_action(expected, true, active, error);
}

bool FlightControlModule::self_check_disarm(const FlightStatus& expected, const std::atomic<bool>* active,
                                           std::string& error) {
    return run_self_check_action(expected, false, active, error) == SelfCheckArmResult::Accepted;
}

SelfCheckArmResult FlightControlModule::run_self_check_action(const FlightStatus& expected, bool arming,
                                                             const std::atomic<bool>* active, std::string& error) {
    std::shared_ptr<mavsdk::MavlinkPassthrough> link;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (self_check_action_) {
            error = "自检飞控指令仍在下发";
            report_command_failed(error);
            return SelfCheckArmResult::Rejected;
        }
        SelfCheckAction action{expected.link_generation, expected.flight_mode, arming, active, false, {}};
        error = self_check_action_error_locked(action);
        if (!error.empty()) {
            if (!active || active->load()) {
                report_command_failed(std::string(arming ? "飞控自检解锁未能下发: " : "飞控自检上锁未能下发: ") +
                                       error);
            }
            return SelfCheckArmResult::Rejected;
        }
        link = self_check_link_;
        self_check_action_ = std::move(action);
    }

    // MAVSDK Action::Arm 可能先切换飞行模式，自检仅发送常规解锁或上锁指令。
    mavsdk::MavlinkPassthrough::CommandLong command{};
    command.command = MAV_CMD_COMPONENT_ARM_DISARM;
    command.target_sysid = link->get_target_sysid();
    command.target_compid = link->get_target_compid();
    command.param1 = arming ? 1.0F : 0.0F;
    command.param2 = 0.0F;
    report_command_started(arming ? "Arm（自检）" : "Disarm（自检）");
    const auto result = link->send_command_long(command);

    SelfCheckAction action = [&]() {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        SelfCheckAction completed = std::move(*self_check_action_);
        self_check_action_.reset();
        return completed;
    }();
    using Result = mavsdk::MavlinkPassthrough::Result;
    if (action.allowed_send && result == Result::Success) {
        SPDLOG_INFO("自检飞控指令已确认（{}）", arming ? "Arm" : "Disarm");
        return SelfCheckArmResult::Accepted;
    }

    error = arming ? "飞控自检解锁指令失败" : "飞控自检上锁指令失败";
    error += "（" + result_text(result) + "）";
    if (!action.blocked_reason.empty()) {
        error += "，" + action.blocked_reason;
    }
    if (!active || active->load()) {
        report_command_failed(error);
    }
    if (!action.allowed_send || result == Result::CommandDenied || result == Result::CommandTemporarilyRejected ||
        result == Result::CommandUnsupported || result == Result::CommandFailed) {
        return SelfCheckArmResult::Rejected;
    }
    return SelfCheckArmResult::Uncertain;
}

std::string FlightControlModule::self_check_action_error_locked(const SelfCheckAction& action) const {
    if (action.active && !action.active->load()) {
        return "自检已中止";
    }
    if (!control_can_advance()) {
        return "飞控控制权不可用";
    }
    const FlightStatus status = flight_status_locked();
    if (!status.connected || !self_check_link_) {
        return "飞控未连接";
    }
    if (status.link_generation != action.link_generation) {
        return "飞控连接已变化";
    }
    const auto now = ManualTakeover::Clock::now();
    if (auto error = self_check_ground_error(status, now, action.arming); !error.empty()) {
        return error;
    }
    if (status.mode_updated != ManualTakeover::Clock::time_point{} && status.flight_mode != action.flight_mode) {
        return "自检期间飞行模式已变化（flight_mode=" + status.flight_mode + "）";
    }
    if (action.arming && (!self_check_telemetry_fresh(status.armed_updated, now) || status.armed)) {
        return "未确认飞机处于上锁状态";
    }
    return {};
}

bool FlightControlModule::allow_outgoing_message(const mavlink_message_t& message) {
    if (const auto command = terminal_protocol::decode_command(message)) {
        return *command == terminal_protocol::kStop ||
               (*command == terminal_protocol::kStart && control_can_advance());
    }
    std::optional<float> arm_param;
    if (message.msgid == MAVLINK_MSG_ID_COMMAND_LONG &&
        mavlink_msg_command_long_get_command(&message) == MAV_CMD_COMPONENT_ARM_DISARM) {
        arm_param = mavlink_msg_command_long_get_param1(&message);
    }
    if (!arm_param) {
        return control_can_advance() || !is_flight_output(message);
    }

    std::unique_lock<std::shared_mutex> lock(cache_mutex_);
    if (!self_check_action_) {
        return control_can_advance();
    }
    auto& action = *self_check_action_;
    if (*arm_param != (action.arming ? 1.0F : 0.0F) ||
        mavlink_msg_command_long_get_param2(&message) != 0.0F || !action.blocked_reason.empty()) {
        return false;
    }
    action.blocked_reason = self_check_action_error_locked(action);
    if (!action.blocked_reason.empty()) {
        return false;
    }
    action.allowed_send = true;
    return true;
}

bool FlightControlModule::takeoff(float height_m, std::string& error) {
    if (!ensure_connected(error, "SetTakeoffAltitude")) {
        return false;
    }
    report_command_started("SetTakeoffAltitude（height_m=" + std::to_string(height_m) + "）");
    const auto set_result = await_action([this, height_m](mavsdk::Action::ResultCallback cb) {
        action_->set_takeoff_altitude_async(height_m, std::move(cb));
    });
    if (set_result != mavsdk::Action::Result::Success) {
        error = "下发飞控SetTakeoffAltitude 失败: " + result_text(set_result);
        report_command_failed(error);
        return false;
    }
    if (!expect_action(ManualTakeover::Action::Takeoff, error) || !ensure_connected(error, "Takeoff")) {
        return false;
    }
    report_command_started("Takeoff（height_m=" + std::to_string(height_m) + "）");
    const auto takeoff_result =
        await_action([this](mavsdk::Action::ResultCallback cb) { action_->takeoff_async(std::move(cb)); });
    if (takeoff_result != mavsdk::Action::Result::Success) {
        action_failed(ManualTakeover::Action::Takeoff);
        error = "下发飞控Takeoff 失败: " + result_text(takeoff_result);
        report_command_failed(error);
        return false;
    }
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        cache_.takeoff_altitude_m = height_m;
    }
    SPDLOG_INFO("下发飞控指令成功: 起飞（Takeoff） height_m={:.1f}", height_m);
    return true;
}

bool FlightControlModule::land(std::string& error) {
    if (!ensure_connected(error, "Land")) {
        return false;
    }
    report_command_started("Land");
    const auto result = await_action([this](mavsdk::Action::ResultCallback cb) { action_->land_async(std::move(cb)); });
    if (result != mavsdk::Action::Result::Success) {
        error = "下发飞控Land 失败: " + result_text(result);
        report_command_failed(error);
        return false;
    }
    SPDLOG_INFO("下发飞控指令成功: 降落（Land）");
    return true;
}

bool FlightControlModule::return_to_launch(std::string& error) {
    if (!ensure_connected(error, "ReturnToLaunch")) {
        return false;
    }
    report_command_started("ReturnToLaunch");
    const auto result =
        await_action([this](mavsdk::Action::ResultCallback cb) { action_->return_to_launch_async(std::move(cb)); });
    if (result != mavsdk::Action::Result::Success) {
        error = "下发飞控ReturnToLaunch 失败: " + result_text(result);
        report_command_failed(error);
        return false;
    }
    SPDLOG_INFO("下发飞控指令成功: 返航（ReturnToLaunch）");
    return true;
}

bool FlightControlModule::hold(std::string& error) {
    if (!ensure_connected(error, "Hold") || !expect_action(ManualTakeover::Action::Hold, error)) {
        return false;
    }
    report_command_started("Hold");
    const auto result = await_action([this](mavsdk::Action::ResultCallback cb) { action_->hold_async(std::move(cb)); });
    if (result != mavsdk::Action::Result::Success) {
        action_failed(ManualTakeover::Action::Hold);
        error = "下发飞控Hold 失败: " + result_text(result);
        report_command_failed(error);
        return false;
    }
    SPDLOG_INFO("下发飞控指令成功: 保持（Hold）");
    return true;
}

bool FlightControlModule::stop_motor(std::string& error) {
    if (!ensure_connected(error, "StopMotor")) {
        return false;
    }
    report_command_started("StopMotor");
    const auto result = await_action([this](mavsdk::Action::ResultCallback cb) { action_->kill_async(std::move(cb)); });
    if (result != mavsdk::Action::Result::Success) {
        error = "下发飞控StopMotor 失败: " + result_text(result);
        report_command_failed(error);
        return false;
    }
    SPDLOG_INFO("下发飞控指令成功: 停桨（StopMotor）");
    return true;
}

bool FlightControlModule::goto_waypoint(const plane::model::GeoPoint& point, std::string& error) {
    return upload_and_start_mission({point}, false, error);
}

bool FlightControlModule::execute_route(const std::vector<plane::model::GeoPoint>& points, std::string& error) {
    return upload_and_start_mission(points, true, error);
}

bool FlightControlModule::upload_and_start_mission(const std::vector<plane::model::GeoPoint>& points, bool fly_through,
                                                   std::string& error) {
    if (!ensure_connected(error, "UploadMission")) {
        return false;
    }
    if (points.empty()) {
        error = "航点列表为空";
        report_command_failed("下发飞控UploadMission 失败: " + error);
        return false;
    }
    // MAVSDK 在新任务上传/启动完成前仍可能保留上一条任务的完成进度。
    // 先清空缓存，避免 MissionNode 将旧的 current == total 误判为本次任务已完成。
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        cache_.mission_current = 0;
        cache_.mission_total = 0;
        cache_.mission_progress_updated = {};
    }
    mavsdk::Mission::MissionPlan plan;
    for (const auto& point : points) {
        mavsdk::Mission::MissionItem item;
        item.latitude_deg = point.latitude;
        item.longitude_deg = point.longitude;
        item.relative_altitude_m = point.height;
        item.speed_m_s = static_cast<float>(config_.fc_route_speed_m_s);
        item.is_fly_through = fly_through;
        plan.mission_items.push_back(item);
    }
    report_command_started("UploadMission（points.size=" + std::to_string(points.size()) + "）");
    const auto upload_result =
        await_async<mavsdk::Mission::Result>([this, plan](mavsdk::Mission::ResultCallback cb) mutable {
            mission_->upload_mission_async(std::move(plan), std::move(cb));
        });
    if (upload_result != mavsdk::Mission::Result::Success) {
        error = "下发飞控UploadMission 失败: " + result_text(upload_result);
        report_command_failed(error);
        return false;
    }
    SPDLOG_INFO("下发飞控指令成功: 上传任务（UploadMission） points.size={} fc_route_speed_m_s={:.2f} fly_through={}",
                points.size(), normalize_log_zero(config_.fc_route_speed_m_s, 2),
                fly_through ? "true" : "false");
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        cache_.mission_current = 0;
        cache_.mission_total = 0;
        cache_.mission_progress_updated = {};
    }
    if (!ensure_connected(error, "StartMission") ||
        !expect_action(ManualTakeover::Action::Mission, error, static_cast<int>(points.size()))) {
        return false;
    }
    report_command_started("StartMission");
    const auto start_result = await_async<mavsdk::Mission::Result>(
        [this](mavsdk::Mission::ResultCallback cb) { mission_->start_mission_async(std::move(cb)); });
    if (start_result != mavsdk::Mission::Result::Success) {
        action_failed(ManualTakeover::Action::Mission);
        error = "下发飞控StartMission 失败: " + result_text(start_result);
        report_command_failed(error);
        return false;
    }
    // start_mission_async 返回前可能还没有收到新任务的首个进度回调。此处再次
    // 建立本次任务的初始进度，确保紧随其后的行为树 tick 必须等待新任务推进。
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (cache_.mission_progress_updated == ManualTakeover::Clock::time_point{}) {
            cache_.mission_current = 0;
            cache_.mission_total = static_cast<int>(points.size());
        }
    }
    SPDLOG_INFO("下发飞控指令成功: 启动任务（StartMission）");
    return true;
}

bool FlightControlModule::set_ned_velocity(const plane::model::NedVelocity& velocity, std::string& error) {
    const std::array values{velocity.north_m_s, velocity.east_m_s, velocity.down_m_s, velocity.yaw_deg};
    if (!std::all_of(values.begin(), values.end(), [](double value) {
            return std::abs(value) <= std::numeric_limits<float>::max();
        })) {
        error = "Offboard 速度或航向超出有限浮点范围";
        report_offboard_error("Offboard 速度", error, true);
        return false;
    }
    return set_velocity_setpoint({static_cast<float>(velocity.north_m_s), static_cast<float>(velocity.east_m_s),
                                  static_cast<float>(velocity.down_m_s), static_cast<float>(velocity.yaw_deg)},
                                 std::nullopt, error);
}

bool FlightControlModule::set_ned_velocity_acceleration(const plane::algorithm::VelocityAccelerationCommand& command,
                                                        double current_yaw_deg, std::string& error) {
    const double yaw_deg = command.yaw_rad ? *command.yaw_rad * (180.0 / kPi) : current_yaw_deg;
    const std::array values{command.vn_m_s, command.ve_m_s, command.vd_m_s, command.an_m_s2,
                            command.ae_m_s2, command.ad_m_s2, yaw_deg};
    if (!std::all_of(values.begin(), values.end(), [](double value) {
            return std::abs(value) <= std::numeric_limits<float>::max();
        })) {
        error = "Offboard 速度、加速度或航向超出有限浮点范围";
        report_offboard_error("Offboard 速度", error, true);
        return false;
    }
    const mavsdk::Offboard::VelocityNedYaw velocity{static_cast<float>(command.vn_m_s),
                                                   static_cast<float>(command.ve_m_s),
                                                   static_cast<float>(command.vd_m_s), static_cast<float>(yaw_deg)};
    const mavsdk::Offboard::AccelerationNed acceleration{static_cast<float>(command.an_m_s2),
                                                         static_cast<float>(command.ae_m_s2),
                                                         static_cast<float>(command.ad_m_s2)};
    return set_velocity_setpoint(velocity, acceleration, error);
}

mavsdk::Offboard::Result FlightControlModule::send_velocity_setpoint_locked() {
    if (!acceleration_setpoint_) {
        return offboard_->set_velocity_ned(velocity_setpoint_);
    }
    // PX4 以 NaN 表示未指定位置。MAVSDK 使用 PositionNedYaw 中的 yaw_deg。
    constexpr float unset_position = std::numeric_limits<float>::quiet_NaN();
    const mavsdk::Offboard::PositionNedYaw position{unset_position, unset_position, unset_position,
                                                   velocity_setpoint_.yaw_deg};
    return offboard_->set_position_velocity_acceleration_ned(position, velocity_setpoint_, *acceleration_setpoint_);
}

bool FlightControlModule::set_velocity_setpoint(mavsdk::Offboard::VelocityNedYaw velocity,
                                               std::optional<mavsdk::Offboard::AccelerationNed> acceleration,
                                               std::string& error) {
    if (!wait_for_control(error)) {
        return false;
    }
    const std::array values{velocity.north_m_s, velocity.east_m_s, velocity.down_m_s, velocity.yaw_deg};
    if (!std::all_of(values.begin(), values.end(), [](float value) { return std::isfinite(value); }) ||
        (acceleration && (!std::isfinite(acceleration->north_m_s2) || !std::isfinite(acceleration->east_m_s2) ||
                          !std::isfinite(acceleration->down_m_s2)))) {
        error = "Offboard 速度、加速度或航向必须为有限数";
        report_offboard_error("Offboard 速度", error, true);
        return false;
    }
    std::lock_guard<std::mutex> lock(offboard_mutex_);
    if (!offboard_ || !connected_) {
        error = "飞控未连接";
        report_offboard_error("Offboard 速度", "Offboard 速度设定值下发失败: " + error);
        return false;
    }
    diagnostics_.offboard_input_validity(connection_generation_.load(), "Offboard 速度", true);
    velocity_setpoint_ = velocity;
    acceleration_setpoint_ = acceleration;
    offboard_setpoint_kind_ = OffboardSetpointKind::VelocityNed;
    if (offboard_active_) {
        return true;
    }
    const mavsdk::Offboard::Result result = send_velocity_setpoint_locked();
    report_offboard_result("Offboard 速度", result);
    if (result != mavsdk::Offboard::Result::Success) {
        error = "Offboard 设定值下发失败: " + result_text(result);
        return false;
    }
    report_command_started("OffboardStart");
    const auto start_result = await_async<mavsdk::Offboard::Result>(
        [this](mavsdk::Offboard::ResultCallback cb) { offboard_->start_async(std::move(cb)); });
    if (start_result != mavsdk::Offboard::Result::Success) {
        error = "下发飞控OffboardStart 失败: " + result_text(start_result);
        report_command_failed(error);
        return false;
    }
    offboard_active_ = true;
    last_offboard_start_ms_ = now_ms();
    if (acceleration) {
        SPDLOG_INFO(
            "下发飞控指令成功: Offboard 速度及加速度启动（north_m_s={:.2f} east_m_s={:.2f} "
            "down_m_s={:.2f} north_m_s2={:.2f} east_m_s2={:.2f} down_m_s2={:.2f} yaw_deg={:.2f}）",
            normalize_log_zero(velocity.north_m_s, 2), normalize_log_zero(velocity.east_m_s, 2),
            normalize_log_zero(velocity.down_m_s, 2), normalize_log_zero(acceleration->north_m_s2, 2),
            normalize_log_zero(acceleration->east_m_s2, 2), normalize_log_zero(acceleration->down_m_s2, 2),
            normalize_log_zero(velocity.yaw_deg, 2));
    } else {
        SPDLOG_INFO(
            "下发飞控指令成功: Offboard 速度启动（north_m_s={:.2f} east_m_s={:.2f} "
            "down_m_s={:.2f} yaw_deg={:.2f}）",
            normalize_log_zero(velocity.north_m_s, 2), normalize_log_zero(velocity.east_m_s, 2),
            normalize_log_zero(velocity.down_m_s, 2), normalize_log_zero(velocity.yaw_deg, 2));
    }
    return true;
}

bool FlightControlModule::set_attitude(const AttitudeSetpoint& command, std::string& error) {
    if (!wait_for_control(error)) {
        return false;
    }
    EulerAttitudeSetpoint converted;
    if (!convert_attitude_setpoint(command, converted, error)) {
        report_offboard_error("Offboard Attitude", "Offboard Attitude 设定值未能下发: " + error, true);
        return false;
    }

    mavsdk::Offboard::Attitude setpoint;
    setpoint.roll_deg = converted.roll_deg;
    setpoint.pitch_deg = converted.pitch_deg;
    setpoint.yaw_deg = converted.yaw_deg;
    setpoint.thrust_value = converted.thrust;

    bool telemetry_offboard = false;
    {
        std::shared_lock<std::shared_mutex> lock(cache_mutex_);
        telemetry_offboard = cache_.flight_mode == mavsdk::Telemetry::FlightMode::Offboard;
    }

    std::lock_guard<std::mutex> lock(offboard_mutex_);
    if (!offboard_ || !connected_) {
        error = "飞控未连接";
        report_offboard_error("Offboard Attitude", "Offboard Attitude 设定值下发失败: " + error);
        return false;
    }
    diagnostics_.offboard_input_validity(connection_generation_.load(), "Offboard Attitude", true);
    attitude_setpoint_ = setpoint;
    offboard_setpoint_kind_ = OffboardSetpointKind::Attitude;
    const mavsdk::Offboard::Result result = offboard_->set_attitude(attitude_setpoint_);
    report_offboard_result("Offboard Attitude", result);
    if (result != mavsdk::Offboard::Result::Success) {
        error = "Offboard Attitude 设定值下发失败: " + result_text(result);
        return false;
    }
    const std::int64_t now = now_ms();
    if (offboard_active_ && telemetry_offboard) {
        return true;
    }
    if (offboard_active_ && now - last_offboard_start_ms_ < kOffboardRestartIntervalMs) {
        return true;
    }
    const bool restarting = offboard_active_;
    report_command_started(restarting ? "OffboardStart（重新启动）" : "OffboardStart");
    const auto start_result = await_async<mavsdk::Offboard::Result>(
        [this](mavsdk::Offboard::ResultCallback cb) { offboard_->start_async(std::move(cb)); });
    if (start_result != mavsdk::Offboard::Result::Success) {
        error = "下发飞控 OffboardStart 失败: " + result_text(start_result);
        report_command_failed(error);
        return false;
    }
    offboard_active_ = true;
    last_offboard_start_ms_ = now;
    SPDLOG_INFO(
        "下发飞控指令成功: Offboard 姿态{}（roll_deg={:.2f} pitch_deg={:.2f} "
        "yaw_deg={:.2f} thrust_value={:.3f}）",
        restarting ? "重新启动" : "启动", normalize_log_zero(attitude_setpoint_.roll_deg, 2),
        normalize_log_zero(attitude_setpoint_.pitch_deg, 2), normalize_log_zero(attitude_setpoint_.yaw_deg, 2),
        normalize_log_zero(attitude_setpoint_.thrust_value, 3));
    return true;
}

bool FlightControlModule::set_attitude_rate(const AttitudeRateSetpoint& command, std::string& error) {
    if (!wait_for_control(error)) {
        return false;
    }
    if (!std::isfinite(command.roll_rate_rad_s) || !std::isfinite(command.pitch_rate_rad_s) ||
        !std::isfinite(command.yaw_rate_rad_s) || !std::isfinite(command.thrust_value)) {
        error = "AttitudeRate 设定值包含非有限值";
        report_offboard_error("Offboard AttitudeRate", error, true);
        return false;
    }

    mavsdk::Offboard::AttitudeRate setpoint;
    setpoint.roll_deg_s = static_cast<float>(command.roll_rate_rad_s * kRadToDeg);
    setpoint.pitch_deg_s = static_cast<float>(command.pitch_rate_rad_s * kRadToDeg);
    setpoint.yaw_deg_s = static_cast<float>(command.yaw_rate_rad_s * kRadToDeg);
    setpoint.thrust_value = std::clamp(static_cast<float>(command.thrust_value), 0.0F, 1.0F);

    bool telemetry_offboard = false;
    {
        std::shared_lock<std::shared_mutex> lock(cache_mutex_);
        telemetry_offboard = cache_.flight_mode == mavsdk::Telemetry::FlightMode::Offboard;
    }

    std::lock_guard<std::mutex> lock(offboard_mutex_);
    if (!offboard_ || !connected_) {
        error = "飞控未连接";
        report_offboard_error("Offboard AttitudeRate", "Offboard AttitudeRate 设定值下发失败: " + error);
        return false;
    }
    diagnostics_.offboard_input_validity(connection_generation_.load(), "Offboard AttitudeRate", true);
    attitude_rate_setpoint_ = setpoint;
    offboard_setpoint_kind_ = OffboardSetpointKind::AttitudeRate;
    const mavsdk::Offboard::Result result = offboard_->set_attitude_rate(attitude_rate_setpoint_);
    report_offboard_result("Offboard AttitudeRate", result);
    if (result != mavsdk::Offboard::Result::Success) {
        error = "Offboard AttitudeRate 设定值下发失败: " + result_text(result);
        return false;
    }
    const std::int64_t now = now_ms();
    if (offboard_active_ && telemetry_offboard) {
        return true;
    }
    if (offboard_active_ && now - last_offboard_start_ms_ < kOffboardRestartIntervalMs) {
        return true;
    }
    const bool restarting = offboard_active_;
    report_command_started(restarting ? "OffboardStart（AttitudeRate 重新启动）" : "OffboardStart（AttitudeRate）");
    const auto start_result = await_async<mavsdk::Offboard::Result>(
        [this](mavsdk::Offboard::ResultCallback cb) { offboard_->start_async(std::move(cb)); });
    if (start_result != mavsdk::Offboard::Result::Success) {
        error = "下发飞控 OffboardStart（AttitudeRate）失败: " + result_text(start_result);
        report_command_failed(error);
        return false;
    }
    offboard_active_ = true;
    last_offboard_start_ms_ = now;
    SPDLOG_INFO(
        "下发飞控指令成功: Offboard 角速率{}（roll_deg_s={:.1f} pitch_deg_s={:.1f} "
        "yaw_deg_s={:.1f} thrust_value={:.3f}）",
        restarting ? "重新启动" : "启动", normalize_log_zero(attitude_rate_setpoint_.roll_deg_s, 1),
        normalize_log_zero(attitude_rate_setpoint_.pitch_deg_s, 1),
        normalize_log_zero(attitude_rate_setpoint_.yaw_deg_s, 1),
        normalize_log_zero(attitude_rate_setpoint_.thrust_value, 3));
    return true;
}

void FlightControlModule::set_high_rate_own_callback(HighRateOwnCallback callback) {
    std::lock_guard<std::mutex> lock(high_rate_mutex_);
    high_rate_own_cb_ = std::move(callback);
}

std::optional<HighRateOwnTelemetry> FlightControlModule::latest_high_rate_own() const {
    std::lock_guard<std::mutex> lock(high_rate_mutex_);
    if (!high_rate_cache_.attitude_valid && !high_rate_cache_.local_position_valid) {
        return std::nullopt;
    }
    HighRateOwnTelemetry copy = high_rate_cache_;
    const double now_s = mono_now_s();
    if (distance_sensor_valid_ && (now_s - distance_sensor_time_s_) <= kDistanceSensorFreshS) {
        copy.agl_m = distance_sensor_m_;
        copy.agl_valid = true;
    } else if (relative_altitude_valid_) {
        copy.agl_m = relative_altitude_m_;
        copy.agl_valid = true;
    } else if (copy.local_position_valid) {
        copy.agl_m = -copy.position_ned_m[2];
        copy.agl_valid = true;
    }
    return copy;
}

bool FlightControlModule::get_cached_flight_control_params(FlightControlParams& params, std::string& error) const {
    std::lock_guard<std::mutex> lock(flight_control_params_mutex_);
    if (!flight_control_params_ready_) {
        error = "飞控系统参数缓存未就绪: " + flight_control_params_error_;
        return false;
    }
    params = flight_control_params_cache_;
    return true;
}

std::optional<TerminalGuidanceStatus> FlightControlModule::terminal_guidance_status() const {
    std::shared_lock<std::shared_mutex> lock(cache_mutex_);
    if (!connected_ || !terminal_guidance_status_ ||
        !terminal_guidance_status_belongs_to_link(*terminal_guidance_status_, link_generation_)) {
        return std::nullopt;
    }
    return terminal_guidance_status_;
}

bool FlightControlModule::send_terminal_guidance_command(
    std::uint8_t desired_state, std::optional<std::uint64_t> expected_link_generation, std::string& error) {
    std::unique_lock<std::shared_mutex> lock(cache_mutex_);
    if (!connected_ || !self_check_link_) {
        error = "飞控未连接";
        return false;
    }
    if (expected_link_generation && *expected_link_generation != link_generation_) {
        error = "飞控连接已变化，拒绝使用旧连接状态下发末制导 Start";
        return false;
    }
    const std::uint8_t target_system_id = self_check_link_->get_target_sysid();
    const std::uint8_t target_component_id = self_check_link_->get_target_compid();
    const auto result = self_check_link_->queue_message(
        [target_system_id, target_component_id, desired_state](MavlinkAddress address, std::uint8_t channel) {
            return terminal_protocol::make_command(address, channel, target_system_id, target_component_id,
                                                   desired_state);
        });
    if (result != mavsdk::MavlinkPassthrough::Result::Success) {
        error = "末制导命令下发失败: " + result_text(result);
        return false;
    }
    error.clear();
    return true;
}

bool FlightControlModule::start_terminal_guidance(std::uint64_t expected_link_generation, std::string& error) {
    if (!control_can_advance()) {
        error = "当前执行因飞控模式切换已中止";
        return false;
    }
    return send_terminal_guidance_command(terminal_protocol::kStart, expected_link_generation, error);
}

bool FlightControlModule::stop_terminal_guidance(std::string& error) {
    return send_terminal_guidance_command(terminal_protocol::kStop, std::nullopt, error);
}

void FlightControlModule::release_offboard_setpoints() {
    std::lock_guard<std::mutex> lock(offboard_mutex_);
    offboard_setpoint_kind_ = OffboardSetpointKind::None;
    acceleration_setpoint_.reset();
    last_offboard_start_ms_ = 0;
    offboard_active_ = false;
    offboard_handover_ = true;
    // 析构 MAVSDK Offboard 插件只停止插件内部的设定值重发，不发送模式切换命令。
    offboard_.reset();
    if (connected_ && system_) {
        offboard_ = std::make_unique<mavsdk::Offboard>(system_);
    }
    SPDLOG_INFO("中制导设定值重发已停止，保持飞控当前 Offboard 模式等待末制导接管");
}

void FlightControlModule::clear_offboard() {
    std::string error;
    wait_for_control(error);
    bool handover_cleanup = false;
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        handover_cleanup = offboard_handover_;
        offboard_handover_ = false;
    }
    if (handover_cleanup) {
        diagnostics_.clear_offboard();
        static_cast<void>(hold(error));
        return;
    }
    std::lock_guard<std::mutex> lock(offboard_mutex_);
    diagnostics_.clear_offboard();
    offboard_setpoint_kind_ = OffboardSetpointKind::None;
    acceleration_setpoint_.reset();
    last_offboard_start_ms_ = 0;
    const bool stop_required = offboard_active_ || (offboard_ && offboard_->is_active());
    offboard_active_ = false;
    if (stop_required && offboard_) {
        if (!expect_action(ManualTakeover::Action::Hold, error)) {
            // 析构只撤销 MAVSDK 内部定时发送，保留飞手选定的飞行模式。
            offboard_.reset();
            if (connected_ && system_) {
                offboard_ = std::make_unique<mavsdk::Offboard>(system_);
            }
            return;
        }
        report_command_started("OffboardStop");
        const auto stop_result = await_async<mavsdk::Offboard::Result>(
            [this](mavsdk::Offboard::ResultCallback cb) { offboard_->stop_async(std::move(cb)); });
        if (stop_result != mavsdk::Offboard::Result::Success) {
            action_failed(ManualTakeover::Action::Hold);
            report_command_failed("下发飞控OffboardStop 失败: " + result_text(stop_result));
        } else {
            SPDLOG_INFO("下发飞控指令成功: Offboard 停止");
        }
    }
}

std::string FlightControlModule::link_state() const { return connected_ ? "connected" : "disconnected"; }

plane::flight_control::FlightStatus FlightControlModule::flight_status() const {
    std::shared_lock<std::shared_mutex> lock(cache_mutex_);
    return flight_status_locked();
}

FlightStatus FlightControlModule::flight_status_locked() const {
    FlightStatus status;
    status.armed = cache_.armed;
    status.in_air = cache_.in_air;
    status.mission_current = cache_.mission_current;
    status.mission_total = cache_.mission_total;
    status.takeoff_altitude_m = cache_.takeoff_altitude_m;
    status.connected = connected_;
    status.on_ground = cache_.landed_state == mavsdk::Telemetry::LandedState::OnGround;
    status.landed_in_air = cache_.landed_state == mavsdk::Telemetry::LandedState::InAir;
    status.armed_updated = cache_.armed_updated;
    status.ground_updated = cache_.ground_updated;
    status.mode_updated = cache_.mode_updated;
    status.flight_mode = magic_enum::enum_name(cache_.flight_mode);
    status.link_generation = link_generation_;
    status.mission_progress_received =
        status.connected && cache_.mission_progress_updated != ManualTakeover::Clock::time_point{};
    status.last_alert_status_text_type = cache_.last_alert_status_text_type;
    status.last_alert_status_text = cache_.last_alert_status_text;
    status.last_alert_status_text_ms = cache_.last_alert_status_text_ms;
    return status;
}

void FlightControlModule::publish_diagnostic(const std::optional<plane::model::Alert>& alert) const {
    if (alert) event_bus_.publish(events::kDiagnostic, *alert);
}

void FlightControlModule::report_command_started(const std::string& operation) const {
    if (!control_can_advance()) return;
    publish_diagnostic(plane::model::Alert{"flight_control_command_started", "开始下发飞控指令：" + operation});
}

void FlightControlModule::report_command_failed(const std::string& detail) const {
    // 接管后旧执行被发送门控正常阻止，不额外生成失败告警。
    if (control_gate_ == ControlGate::Takeover) return;
    report_error(detail);
    publish_diagnostic(plane::model::Alert{"flight_control_command_failed", detail});
}

void FlightControlModule::report_offboard_error(const std::string& operation, const std::string& error,
                                              bool invalid_input) {
    if (!control_can_advance()) return;
    if (invalid_input) diagnostics_.offboard_input_validity(connection_generation_.load(), operation, false);
    auto alert = diagnostics_.offboard_result(connection_generation_.load(), operation, error);
    if (alert && !error.empty()) report_error(error);
    publish_diagnostic(alert);
}

void FlightControlModule::report_offboard_result(const std::string& operation, mavsdk::Offboard::Result result) {
    report_offboard_error(operation, result == mavsdk::Offboard::Result::Success
                                         ? std::string{}
                                         : operation + " 设定值下发失败: " + result_text(result));
}

void FlightControlModule::report_error(const std::string& detail) const {
    SPDLOG_ERROR("飞控错误: {}", detail);
    FlightControlError event;
    event.detail = detail;
    event_bus_.publish(events::kError, event);
}

}  // namespace plane::flight_control

#include "flight_control/flight_control_module.h"

#include <mavsdk/mavlink_include.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <future>
#include <limits>
#include <magic_enum/magic_enum.hpp>
#include <system_error>
#include <utility>

#include "algorithm/midcourse_alg.h"
#include "core/log_value.h"
#include "core/time_utils.h"
#include "flight_control/attitude_conversion.h"
#include "flight_control/flight_control_events.h"
#include "flight_control/px4_flight_mode.h"
#include "flight_control/smooth_brake.h"
#include "flight_control/terminal_guidance_diagnostics.h"
#include "flight_control/terminal_guidance_protocol.h"
#include "state/state_events.h"

namespace plane::flight_control {

using plane::core::now_ms;
using plane::core::normalize_log_zero;

namespace {

constexpr int kMonitorIntervalMs = 200;
constexpr int kOffboardIntervalMs = 50;
constexpr int kWaitLogIntervalMs = 5000;
constexpr int kFlightControlParamsRetryIntervalMs = 5000;
constexpr auto kAsyncRpcTimeout = std::chrono::seconds(15);
constexpr auto kStartOffboardTimeout = std::chrono::seconds(2);
constexpr auto kStopOffboardTimeout = std::chrono::milliseconds(500);
constexpr int kBodyRatePrestartFrames = 3;
constexpr auto kBodyRatePrestartInterval = std::chrono::milliseconds(20);
constexpr double kLandedStateRateHz = 2.0;
// 场景 02 的机载 MAVLink 链路会按带宽压低遥测速率。
constexpr double kSimLandedStateRateHz = 10.0;
constexpr double kFixedwingMetricsRateHz = 2.0;
constexpr int kCurrentModeRateHz = 20;
constexpr float kCurrentModeIntervalUs = 1000000.0F / static_cast<float>(kCurrentModeRateHz);
constexpr int kRcChannelsRateHz = 20;
constexpr float kRcChannelsIntervalUs = 1000000.0F / static_cast<float>(kRcChannelsRateHz);
constexpr int kGpsTimeSyncFixRateHz = 1;
constexpr auto kGpsTimeSyncRateRetryInterval = std::chrono::seconds(5);
constexpr auto kTimeSyncLogInterval = std::chrono::seconds(60);
constexpr int kTimeSyncRecoveryFrames = 5;
constexpr double kTimeSyncLargeOffsetMs = 500.0;
constexpr double kTimeSyncConvergedOffsetMs = 50.0;
constexpr auto kCurrentModeFreshness = std::chrono::seconds(3);
constexpr double kDisableStreamRateHz = -1.0;
constexpr float kDisableMessageIntervalUs = -1.0F;
constexpr auto kLandedStateStreamRetryInterval = std::chrono::seconds(5);
constexpr auto kMotionRateRetryInterval = std::chrono::seconds(5);
constexpr double kPi = 3.14159265358979323846;

template <typename Result>
std::string result_text(Result result) {
    return std::string(magic_enum::enum_name(result));
}

mavsdk::Offboard::Result send_velocity_setpoint_on(
    const std::shared_ptr<mavsdk::Offboard>& offboard, const mavsdk::Offboard::VelocityNedYaw& velocity,
    const std::optional<mavsdk::Offboard::AccelerationNed>& acceleration) {
    if (!acceleration) {
        return offboard->set_velocity_ned(velocity);
    }
    // PX4 以 NaN 表示未指定位置。MAVSDK 使用 PositionNedYaw 中的 yaw_deg。
    constexpr float unset_position = std::numeric_limits<float>::quiet_NaN();
    const mavsdk::Offboard::PositionNedYaw position{unset_position, unset_position, unset_position, velocity.yaw_deg};
    return offboard->set_position_velocity_acceleration_ned(position, velocity, *acceleration);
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

std::uint16_t extract_rc_channel_raw(const mavlink_rc_channels_t& rc, int channel) {
    switch (channel) {
        case 1: return rc.chan1_raw;
        case 2: return rc.chan2_raw;
        case 3: return rc.chan3_raw;
        case 4: return rc.chan4_raw;
        case 5: return rc.chan5_raw;
        case 6: return rc.chan6_raw;
        case 7: return rc.chan7_raw;
        case 8: return rc.chan8_raw;
        case 9: return rc.chan9_raw;
        case 10: return rc.chan10_raw;
        case 11: return rc.chan11_raw;
        case 12: return rc.chan12_raw;
        case 13: return rc.chan13_raw;
        case 14: return rc.chan14_raw;
        case 15: return rc.chan15_raw;
        case 16: return rc.chan16_raw;
        case 17: return rc.chan17_raw;
        case 18: return rc.chan18_raw;
        default: return 0;
    }
}

RcSmoothTakeoverConfig make_rc_smooth_takeover_config(const plane::core::AppConfig& config) {
    RcSmoothTakeoverConfig out{};
    out.enabled = config.fc_rc_smooth_takeover_enabled;
    out.channel = config.fc_rc_smooth_takeover_channel;
    out.high_us = config.fc_rc_smooth_takeover_high_us;
    out.low_us = config.fc_rc_smooth_takeover_low_us;
    out.debounce_ms = config.fc_rc_smooth_takeover_debounce_ms;
    return out;
}

GpsTimeSyncConfig make_gps_time_sync_config(const plane::core::AppConfig& config) {
    GpsTimeSyncConfig out{};
    out.enabled = config.fc_gps_time_sync_enabled && !config.is_sim;
    out.sock_path = config.fc_gps_time_sync_sock_path;
    return out;
}

}  // namespace

FlightControlModule::FlightControlModule(plane::core::EventBus& event_bus, const plane::core::AppConfig& config)
    : event_bus_(event_bus),
      config_(config),
      rc_smooth_takeover_(make_rc_smooth_takeover_config(config)),
      gps_time_sync_(make_gps_time_sync_config(config)) {}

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
    if (running_.load()) {
        return true;
    }
    publish_diagnostic(diagnostics_.link(connection_generation_.load(), false));
    // PX4 SITL 将 MAVSDK 的 GroundStation 心跳作为通过 GCS 预检的依据。真实机仍以
    // CompanionComputer 身份接入，避免仿真专用身份进入实机链路。
    const mavsdk::ComponentType component_type =
        config_.is_sim ? mavsdk::ComponentType::GroundStation : mavsdk::ComponentType::CompanionComputer;
    auto mavsdk = std::make_shared<mavsdk::Mavsdk>(mavsdk::Mavsdk::Configuration{component_type});
    mavsdk->intercept_outgoing_messages_async(
        [this](mavlink_message_t& message) { return allow_outgoing_message(message); });
    SPDLOG_INFO("飞控会话身份: {}{}", config_.is_sim ? "GroundStation" : "CompanionComputer",
                config_.is_sim ? "（仿真提供 GCS 心跳）" : "（实机机载计算机）");
    mavsdk->set_heartbeat_timeout_s(static_cast<double>(config_.fc_heartbeat_timeout_ms) / 1000.0);

    const std::string url = connection_url();
    const mavsdk::ConnectionResult result = mavsdk->add_any_connection(url);
    if (result != mavsdk::ConnectionResult::Success) {
        mavsdk->intercept_outgoing_messages_async(nullptr);
        report_command_failed("飞控连接初始化失败: " + url + " (" + result_text(result) + ")");
        return false;
    }
    SPDLOG_INFO("飞控连接参数: url={} fc_heartbeat_timeout_ms={} telemetry_rate_hz={} attitude_rate_hz={}", url,
                config_.fc_heartbeat_timeout_ms, config_.fc_telemetry_rate_hz,
                plane::core::effective_fc_attitude_rate_hz(config_));
    if (gps_time_sync_active()) {
        SPDLOG_INFO("飞控 GPS 校时已启用: sock_path={} system_time_rate_hz={} gps_fix_rate_hz={}",
                    config_.fc_gps_time_sync_sock_path, config_.fc_gps_time_sync_rate_hz, kGpsTimeSyncFixRateHz);
    } else if (config_.fc_gps_time_sync_enabled && config_.is_sim) {
        SPDLOG_INFO("仿真模式已自动禁用飞控 GPS 校时（避免仿真时间改写板卡时钟）");
    }

    {
        std::lock_guard<std::mutex> lock(plugin_set_mutex_);
        mavsdk_ = std::move(mavsdk);
    }
    running_ = true;
    manual_takeover_thread_ = std::thread([this]() { manual_takeover_loop(); });
    rc_smooth_takeover_thread_ = std::thread([this]() { rc_smooth_takeover_loop(); });
    monitor_thread_ = std::thread([this]() { monitor_loop(); });
    offboard_thread_ = std::thread([this]() { offboard_loop(); });
    SPDLOG_INFO("模块启动完成: {}", name());
    return true;
}

void FlightControlModule::stop() {
    const bool was_running = running_.load();
    if (was_running) {
        // 先以短超时尝试退出 Offboard，再停止后台线程并唤醒剩余等待调用。
        clear_offboard_impl(/*during_stop=*/true);
    }
    running_.store(false);
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        control_cv_.notify_all();
    }
    {
        std::lock_guard<std::mutex> lock(rc_takeover_mutex_);
        rc_takeover_cv_.notify_all();
    }
    await_hub_.notify_all();

    if (rc_smooth_takeover_thread_.joinable()) {
        rc_smooth_takeover_thread_.join();
    }
    if (manual_takeover_thread_.joinable()) {
        manual_takeover_thread_.join();
    }
    if (offboard_thread_.joinable()) {
        offboard_thread_.join();
    }
    if (monitor_thread_.joinable()) {
        monitor_thread_.join();
    }
    set_motion_state_listener({});

    std::shared_ptr<mavsdk::Mavsdk> mavsdk;
    {
        std::lock_guard<std::mutex> lock(plugin_set_mutex_);
        mavsdk = mavsdk_;
    }
    if (mavsdk) {
        mavsdk->intercept_outgoing_messages_async(nullptr);
    }
    detach_system();
    {
        std::lock_guard<std::mutex> lock(plugin_set_mutex_);
        mavsdk_.reset();
    }
    gps_time_sync_sender_.close_fd();
}

void FlightControlModule::release() {}

void FlightControlModule::begin_control(std::uint64_t execution_id) {
    std::lock_guard<std::mutex> lock(control_mutex_);
    execution_id_ = execution_id;
    canceled_execution_id_.store(0, std::memory_order_release);
    smooth_brake_aborted_.store(false, std::memory_order_release);
    active_execution_id_.store(execution_id, std::memory_order_release);
    control_mission_total_ = 0;
    manual_takeover_.start();
}

void FlightControlModule::cancel_execution(std::uint64_t execution_id) {
    if (execution_id == 0) {
        return;
    }
    if (active_execution_id_.load(std::memory_order_acquire) == execution_id) {
        canceled_execution_id_.store(execution_id, std::memory_order_release);
        control_cv_.notify_all();
        await_hub_.notify_all();
    }
}

void FlightControlModule::abort_smooth_brake() {
    smooth_brake_aborted_.store(true, std::memory_order_release);
    control_cv_.notify_all();
    await_hub_.notify_all();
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
    active_execution_id_.store(0, std::memory_order_release);
    canceled_execution_id_.store(0, std::memory_order_release);
    manual_takeover_.finish();
    takeover_event_.reset();
    control_gate_ = ControlGate::Open;
    return true;
}

bool FlightControlModule::control_can_advance() const { return control_gate_ == ControlGate::Open; }

bool FlightControlModule::is_takeover_or_canceled() const {
    if (control_gate_.load() == ControlGate::Takeover) {
        return true;
    }
    const std::uint64_t active_id = active_execution_id_.load(std::memory_order_acquire);
    return active_id != 0 && canceled_execution_id_.load(std::memory_order_acquire) == active_id;
}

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
        control_cv_.notify_all();
    }
    return true;
}

void FlightControlModule::action_failed(ManualTakeover::Action action) {
    bool entered_takeover = false;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        manual_takeover_.action_failed(action);
        if (control_gate_ == ControlGate::CheckingHold) {
            entered_takeover = apply_takeover_result_locked(
                manual_takeover_.update(takeover_evidence_locked(), ManualTakeover::Clock::now()));
        }
    }
    if (entered_takeover) {
        await_hub_.notify_all();
    }
}

ManualTakeover::Evidence FlightControlModule::takeover_evidence_locked() const {
    std::shared_lock<std::shared_mutex> lock(cache_mutex_);
    return {control_mission_total_ > 0 && cache_.mission_progress_updated >= mission_requested_at_ &&
            cache_.mission_total == control_mission_total_ && cache_.mission_current >= cache_.mission_total};
}

bool FlightControlModule::apply_takeover_result_locked(const ManualTakeover::Result& result) {
    if (control_gate_ == ControlGate::Takeover) {
        return false;
    }
    bool entered_takeover = false;
    if (result.takeover && execution_id_ != 0) {
        control_gate_ = ControlGate::Takeover;
        takeover_event_ = ManualTakeoverEvent{execution_id_, std::string(magic_enum::enum_name(*result.takeover)),
                                             std::string(magic_enum::enum_name(result.previous))};
        entered_takeover = true;
    } else {
        control_gate_ = result.pending ? ControlGate::CheckingHold : ControlGate::Open;
    }
    control_cv_.notify_all();
    return entered_takeover;
}

void FlightControlModule::update_takeover_evidence() {
    if (control_gate_ != ControlGate::CheckingHold) {
        return;
    }
    bool entered_takeover = false;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        entered_takeover = apply_takeover_result_locked(
            manual_takeover_.update(takeover_evidence_locked(), ManualTakeover::Clock::now()));
    }
    if (entered_takeover) {
        await_hub_.notify_all();
    }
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
                   deadline && control_gate_ != ControlGate::Takeover) {
            if (control_cv_.wait_until(lock, *deadline) == std::cv_status::timeout) {
                const bool entered_takeover = apply_takeover_result_locked(
                    manual_takeover_.update(takeover_evidence_locked(), ManualTakeover::Clock::now()));
                if (entered_takeover) {
                    lock.unlock();
                    await_hub_.notify_all();
                    lock.lock();
                }
            }
        } else {
            control_cv_.wait(lock);
        }
    }
}

void FlightControlModule::rc_smooth_takeover_loop() {
    std::unique_lock<std::mutex> lock(rc_takeover_mutex_);
    while (running_) {
        if (rc_smooth_takeover_event_) {
            auto event = std::move(*rc_smooth_takeover_event_);
            rc_smooth_takeover_event_.reset();
            lock.unlock();
            event_bus_.publish(events::kRcSmoothTakeover, event);
            lock.lock();
        } else {
            rc_takeover_cv_.wait(lock, [this]() { return !running_ || rc_smooth_takeover_event_.has_value(); });
        }
    }
}

std::shared_ptr<const FlightControlModule::PluginSet> FlightControlModule::current_plugins() const {
    std::lock_guard<std::mutex> lock(plugin_set_mutex_);
    return plugins_;
}

void FlightControlModule::reset_offboard_state() {
    std::lock_guard<std::mutex> lock(offboard_mutex_);
    offboard_active_ = false;
    offboard_start_attempted_ = false;
    offboard_handover_ = false;
    offboard_started_at_ = {};
    offboard_setpoint_kind_ = OffboardSetpointKind::None;
    acceleration_setpoint_.reset();
    ++offboard_generation_;
}

mavsdk::Action::Result FlightControlModule::await_action_result(
    const std::function<void(mavsdk::Action::ResultCallback)>& register_callback, bool allow_when_canceled,
    bool bypass_takeover) {
    return await_hub_.await<mavsdk::Action::Result>(
        register_callback, mavsdk::Action::Result::ConnectionError, mavsdk::Action::Result::Timeout, kAsyncRpcTimeout,
        [this, allow_when_canceled, bypass_takeover]() {
            if (!running_.load() || !connected_.load()) {
                return true;
            }
            if (bypass_takeover) {
                const std::uint64_t active_id = active_execution_id_.load(std::memory_order_acquire);
                return active_id != 0 && canceled_execution_id_.load(std::memory_order_acquire) == active_id;
            }
            if (control_gate_.load() == ControlGate::Takeover) {
                return true;
            }
            if (allow_when_canceled) {
                return smooth_brake_aborted_.load(std::memory_order_acquire);
            }
            return is_takeover_or_canceled();
        });
}

mavsdk::Mission::Result FlightControlModule::await_mission_result(
    const std::function<void(mavsdk::Mission::ResultCallback)>& register_callback) {
    return await_hub_.await<mavsdk::Mission::Result>(
        register_callback, mavsdk::Mission::Result::NoSystem, mavsdk::Mission::Result::Timeout, kAsyncRpcTimeout,
        [this]() { return !running_.load() || !connected_.load() || is_takeover_or_canceled(); });
}

mavsdk::Offboard::Result FlightControlModule::await_offboard_result(
    const std::function<void(mavsdk::Offboard::ResultCallback)>& register_callback, std::chrono::milliseconds timeout,
    bool allow_when_stopping) {
    return await_hub_.await<mavsdk::Offboard::Result>(
        register_callback, mavsdk::Offboard::Result::ConnectionError, mavsdk::Offboard::Result::Timeout, timeout,
        [this, allow_when_stopping]() {
            if (!connected_.load() || control_gate_.load() == ControlGate::Takeover) {
                return true;
            }
            if (allow_when_stopping) {
                return smooth_brake_aborted_.load(std::memory_order_acquire);
            }
            return !running_.load() || is_takeover_or_canceled();
        });
}

void FlightControlModule::monitor_loop() {
    while (running_) {
        std::this_thread::sleep_for(std::chrono::milliseconds(kMonitorIntervalMs));
        if (!running_) {
            break;
        }
        std::shared_ptr<mavsdk::Mavsdk> mavsdk;
        std::shared_ptr<const PluginSet> plugins;
        {
            std::lock_guard<std::mutex> lock(plugin_set_mutex_);
            mavsdk = mavsdk_;
            plugins = plugins_;
        }
        if (!mavsdk) {
            continue;
        }
        const std::vector<std::shared_ptr<mavsdk::System>> systems = mavsdk->systems();
        if (!plugins || !plugins->system) {
            for (const auto& candidate : systems) {
                if (candidate->has_autopilot()) {
                    attach_system(candidate);
                    break;
                }
            }
            if (!current_plugins()) {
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
            if (candidate.get() == plugins->system.get()) {
                found = true;
                break;
            }
        }
        if (!found) {
            detach_system();
            continue;
        }
        if (!running_) {
            break;
        }
        request_landed_state_stream_if_needed();
        request_motion_telemetry_rates_if_needed();
        request_current_mode_stream_if_needed();
        request_rc_channels_stream_if_needed();
        suppress_raw_unused_streams_if_needed();
        request_gps_time_sync_streams_if_needed();
        refresh_flight_control_params_cache_if_needed();
    }
}

void FlightControlModule::attach_system(const std::shared_ptr<mavsdk::System>& system) {
    std::shared_ptr<mavsdk::Mavsdk> mavsdk;
    {
        std::lock_guard<std::mutex> lock(plugin_set_mutex_);
        mavsdk = mavsdk_;
    }
    if (!mavsdk || !system) {
        return;
    }

    const auto generation = ++connection_generation_;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        cache_.position_updated = {};
        cache_.motion_updated = {};
        cache_.body_rate_valid = false;
    }

    auto bundle = std::make_shared<PluginSet>();
    bundle->mavsdk = mavsdk;
    bundle->system = system;
    bundle->action = std::make_shared<mavsdk::Action>(system);
    bundle->telemetry = std::make_shared<mavsdk::Telemetry>(system);
    bundle->mission = std::make_shared<mavsdk::Mission>(system);
    bundle->param = std::make_shared<mavsdk::Param>(system);
    bundle->passthrough = std::make_shared<mavsdk::MavlinkPassthrough>(system);

    auto offboard = std::make_shared<mavsdk::Offboard>(system);
    const std::uint8_t target_system_id = bundle->passthrough->get_target_sysid();
    const std::uint8_t target_component_id = bundle->passthrough->get_target_compid();
    const std::uint8_t own_system_id = bundle->passthrough->get_our_sysid();
    const std::uint8_t own_component_id = bundle->passthrough->get_our_compid();
    const auto terminal_guidance_handle = bundle->passthrough->subscribe_message(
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
    const auto current_mode_handle = bundle->passthrough->subscribe_message(
        MAVLINK_MSG_ID_CURRENT_MODE,
        [this, generation, target_system_id, target_component_id](const mavlink_message_t& message) {
            if (message.sysid != target_system_id || message.compid != target_component_id) {
                return;
            }
            mavlink_current_mode_t current_mode{};
            mavlink_msg_current_mode_decode(&message, &current_mode);
            const auto mode = decode_px4_custom_mode(current_mode.custom_mode);
            if (mode == mavsdk::Telemetry::FlightMode::Unknown) {
                return;
            }
            on_flight_mode_observed(generation, mode, /*from_current_mode=*/true);
        });
    mavsdk::MavlinkPassthrough::MessageHandle rc_channels_handle{};
    if (config_.fc_rc_smooth_takeover_enabled) {
        const int rc_channel = config_.fc_rc_smooth_takeover_channel;
        rc_channels_handle = bundle->passthrough->subscribe_message(
            MAVLINK_MSG_ID_RC_CHANNELS,
            [this, generation, target_system_id, target_component_id, rc_channel](const mavlink_message_t& message) {
                if (message.sysid != target_system_id || message.compid != target_component_id) {
                    return;
                }
                std::string current_flight_mode;
                {
                    std::shared_lock<std::shared_mutex> lock(cache_mutex_);
                    if (!connected_ || connection_generation_ != generation) {
                        return;
                    }
                    current_flight_mode = std::string(magic_enum::enum_name(cache_.flight_mode));
                }
                mavlink_rc_channels_t rc{};
                mavlink_msg_rc_channels_decode(&message, &rc);
                const std::uint16_t raw_pwm_us = extract_rc_channel_raw(rc, rc_channel);
                const auto now = RcSmoothTakeoverDetector::Clock::now();
                RcSmoothTakeoverDetector::Observation obs{};
                {
                    std::lock_guard<std::mutex> lock(rc_takeover_mutex_);
                    obs = rc_smooth_takeover_.observe(rc.chancount, raw_pwm_us, now);
                    if (obs.triggered) {
                        rc_smooth_takeover_event_ =
                            RcSmoothTakeoverEvent{rc_channel, raw_pwm_us, current_flight_mode, now};
                    }
                }
                if (obs.baseline_established) {
                    SPDLOG_INFO("遥控器平滑接管通道基线已建立: channel={} band={} state={} pwm_us={} flight_mode={}",
                                rc_channel, rc_three_pos_band_text(obs.current_band), rc_switch_state_text(obs.current),
                                obs.pwm_us, current_flight_mode);
                } else if (obs.state_changed || obs.band_changed) {
                    SPDLOG_INFO(
                        "遥控器平滑接管通道切换: channel={} band={}->{} state={}->{} pwm_us={} triggered={} "
                        "flight_mode={}",
                        rc_channel, rc_three_pos_band_text(obs.previous_band),
                        rc_three_pos_band_text(obs.current_band), rc_switch_state_text(obs.previous),
                        rc_switch_state_text(obs.current), obs.pwm_us, obs.triggered ? "true" : "false",
                        current_flight_mode);
                }
                if (obs.triggered) {
                    SPDLOG_WARN("遥控器平滑接管通道触发 1->0 下降沿: channel={} pwm_us={} flight_mode={}",
                                rc_channel, obs.pwm_us, current_flight_mode);
                    rc_takeover_cv_.notify_all();
                }
            });
    }
    mavsdk::MavlinkPassthrough::MessageHandle gps_raw_int_handle{};
    mavsdk::MavlinkPassthrough::MessageHandle system_time_handle{};
    if (gps_time_sync_active()) {
        gps_raw_int_handle = bundle->passthrough->subscribe_message(
            MAVLINK_MSG_ID_GPS_RAW_INT,
            [this, generation, target_system_id, target_component_id](const mavlink_message_t& message) {
                if (message.sysid != target_system_id || message.compid != target_component_id) {
                    return;
                }
                std::uint64_t observed_link_gen = 0;
                {
                    std::shared_lock<std::shared_mutex> lock(cache_mutex_);
                    if (!connected_ || connection_generation_ != generation) {
                        return;
                    }
                    observed_link_gen = link_generation_;
                }
                mavlink_gps_raw_int_t gps{};
                mavlink_msg_gps_raw_int_decode(&message, &gps);
                bool fix_degraded = false;
                {
                    std::lock_guard<std::mutex> lock(time_sync_mutex_);
                    if (!connected_.load() || connection_generation_.load() != generation ||
                        time_sync_link_generation_ != observed_link_gen) {
                        return;
                    }
                    fix_degraded =
                        gps_time_sync_.observe_gps_fix(gps.fix_type, gps.satellites_visible, GpsTimeSync::Clock::now());
                }
                if (fix_degraded) {
                    SPDLOG_WARN("飞控 GPS 定位退化，已暂停飞控 GPS 校时: fix_type={} satellites_visible={}",
                                static_cast<unsigned int>(gps.fix_type),
                                static_cast<unsigned int>(gps.satellites_visible));
                }
            });
        system_time_handle = bundle->passthrough->subscribe_message(
            MAVLINK_MSG_ID_SYSTEM_TIME,
            [this, generation, target_system_id, target_component_id](const mavlink_message_t& message) {
                if (message.sysid != target_system_id || message.compid != target_component_id) {
                    return;
                }
                struct timeval wall_now{};
                ::gettimeofday(&wall_now, nullptr);
                const auto mono_now = GpsTimeSync::Clock::now();
                std::uint64_t observed_link_gen = 0;
                GpsTimeSyncGate gate{};
                gate.task_or_command_active = active_execution_id_.load(std::memory_order_acquire) != 0;
                {
                    std::shared_lock<std::shared_mutex> lock(cache_mutex_);
                    if (!connected_ || connection_generation_ != generation) {
                        return;
                    }
                    observed_link_gen = link_generation_;
                    gate.armed_known = cache_.armed_updated != ManualTakeover::Clock::time_point{};
                    gate.armed = cache_.armed;
                    gate.ground_known = cache_.ground_updated != ManualTakeover::Clock::time_point{};
                    gate.on_ground = !cache_.in_air && cache_.landed_state == mavsdk::Telemetry::LandedState::OnGround;
                }
                mavlink_system_time_t sys_time{};
                mavlink_msg_system_time_decode(&message, &sys_time);

                GpsTimeSync::Decision decision{};
                bool log_paused = false;
                bool log_waiting_gps = false;
                bool log_invalid_utc = false;
                bool log_clock_jump = false;
                {
                    std::lock_guard<std::mutex> lock(time_sync_mutex_);
                    if (!connected_.load() || connection_generation_.load() != generation ||
                        time_sync_link_generation_ != observed_link_gen) {
                        return;
                    }
                    decision = gps_time_sync_.observe_system_time(sys_time.time_unix_usec, mono_now, wall_now, gate);
                    if (decision.outcome == GpsTimeSync::Outcome::PausedByTaskOrFlight) {
                        if (time_sync_state_ != TimeSyncRuntimeState::Paused ||
                            last_time_sync_pause_reason_ != decision.pause_reason) {
                            time_sync_state_ = TimeSyncRuntimeState::Paused;
                            last_time_sync_pause_reason_ = decision.pause_reason;
                            time_sync_consecutive_sent_ = 0;
                            log_paused = true;
                        }
                    } else if (decision.outcome == GpsTimeSync::Outcome::WaitingGpsFix) {
                        const bool entered = time_sync_state_ != TimeSyncRuntimeState::WaitingGpsFix;
                        time_sync_state_ = TimeSyncRuntimeState::WaitingGpsFix;
                        last_time_sync_pause_reason_ = GpsTimeSyncPauseReason::None;
                        time_sync_consecutive_sent_ = 0;
                        if (entered || last_time_sync_wait_gps_log_at_ == std::chrono::steady_clock::time_point{} ||
                            mono_now - last_time_sync_wait_gps_log_at_ >= kTimeSyncLogInterval) {
                            last_time_sync_wait_gps_log_at_ = mono_now;
                            log_waiting_gps = true;
                        }
                    } else if (decision.outcome == GpsTimeSync::Outcome::InvalidUtcRange) {
                        time_sync_consecutive_sent_ = 0;
                        if (last_time_sync_utc_warn_at_ == std::chrono::steady_clock::time_point{} ||
                            mono_now - last_time_sync_utc_warn_at_ >= kTimeSyncLogInterval) {
                            last_time_sync_utc_warn_at_ = mono_now;
                            log_invalid_utc = true;
                        }
                    } else if (decision.outcome == GpsTimeSync::Outcome::ClockJumpReset) {
                        time_sync_consecutive_sent_ = 0;
                        if (last_time_sync_jump_warn_at_ == std::chrono::steady_clock::time_point{} ||
                            mono_now - last_time_sync_jump_warn_at_ >= kTimeSyncLogInterval) {
                            last_time_sync_jump_warn_at_ = mono_now;
                            log_clock_jump = true;
                        }
                    }
                }

                if (log_paused) {
                    SPDLOG_INFO("暂停飞控 GPS 校时投递（保持当前已驯服时钟）: reason={} offset_ms={:.2f}",
                                gps_time_sync_pause_reason_text(decision.pause_reason),
                                normalize_log_zero(decision.offset_ms, 2));
                    return;
                }
                if (log_waiting_gps) {
                    SPDLOG_INFO("暂未投递飞控 GPS 校时样本: reason=等待有效 3D Fix fix_type={} satellites_visible={}",
                                static_cast<unsigned int>(decision.fix_type),
                                static_cast<unsigned int>(decision.satellites_visible));
                    return;
                }
                if (log_invalid_utc) {
                    SPDLOG_WARN("忽略非法飞控 SYSTEM_TIME 时间戳（超出有效 UTC 范围）: time_unix_usec={}",
                                decision.curr_unix_usec);
                    return;
                }
                if (log_clock_jump) {
                    SPDLOG_WARN(
                        "检测到飞控 SYSTEM_TIME 跳变或回退，已重置基线重新预热（不更新本次样本）: "
                        "prev_unix_usec={} curr_unix_usec={} delta_unix_ms={:.2f} delta_mono_ms={:.2f}",
                        decision.prev_unix_usec, decision.curr_unix_usec,
                        normalize_log_zero(decision.delta_unix_ms, 2), normalize_log_zero(decision.delta_mono_ms, 2));
                    return;
                }
                if (decision.outcome != GpsTimeSync::Outcome::ReadyToSend || !decision.sample) {
                    return;
                }

                // 在释放全部业务锁后执行非阻塞 Unix Datagram 投递，遵循 ARCHITECTURE 锁外 I/O 契约。
                int send_errno = 0;
                const bool sent_ok =
                    gps_time_sync_sender_.send(config_.fc_gps_time_sync_sock_path, *decision.sample, send_errno);

                bool log_first_sent = false;
                bool log_resumed = false;
                std::string resumed_from;
                bool log_converged = false;
                bool log_heartbeat = false;
                bool log_send_failed = false;
                std::uint64_t sent_count = 0;
                {
                    std::lock_guard<std::mutex> lock(time_sync_mutex_);
                    if (!connected_.load() || connection_generation_.load() != generation ||
                        time_sync_link_generation_ != observed_link_gen) {
                        return;
                    }
                    if (!sent_ok) {
                        time_sync_state_ = TimeSyncRuntimeState::SendError;
                        time_sync_consecutive_sent_ = 0;
                        if (last_time_sync_send_warn_at_ == std::chrono::steady_clock::time_point{} ||
                            mono_now - last_time_sync_send_warn_at_ >= kTimeSyncLogInterval) {
                            last_time_sync_send_warn_at_ = mono_now;
                            log_send_failed = true;
                        }
                    } else {
                        ++time_sync_sent_count_;
                        sent_count = time_sync_sent_count_;
                        ++time_sync_consecutive_sent_;
                        const double abs_offset_ms = std::abs(decision.offset_ms);
                        if (abs_offset_ms > kTimeSyncLargeOffsetMs) {
                            time_sync_saw_large_offset_ = true;
                            time_sync_converged_logged_ = false;
                        } else if (time_sync_saw_large_offset_ && !time_sync_converged_logged_ &&
                                   abs_offset_ms <= kTimeSyncConvergedOffsetMs) {
                            time_sync_converged_logged_ = true;
                            log_converged = true;
                        }

                        if (!time_sync_has_ever_sent_) {
                            time_sync_has_ever_sent_ = true;
                            time_sync_state_ = TimeSyncRuntimeState::Syncing;
                            last_time_sync_pause_reason_ = GpsTimeSyncPauseReason::None;
                            last_time_sync_heartbeat_at_ = mono_now;
                            log_first_sent = true;
                        } else if (time_sync_state_ == TimeSyncRuntimeState::SendError) {
                            // 从发送故障恢复须连续稳定 5 帧，避免抖动击穿 60 s 限频触发高频 fflush。
                            if (time_sync_consecutive_sent_ >= kTimeSyncRecoveryFrames) {
                                time_sync_state_ = TimeSyncRuntimeState::Syncing;
                                last_time_sync_heartbeat_at_ = mono_now;
                                resumed_from = "投递失败";
                                log_resumed = true;
                            }
                        } else if (time_sync_state_ == TimeSyncRuntimeState::Paused ||
                                   time_sync_state_ == TimeSyncRuntimeState::WaitingGpsFix) {
                            resumed_from = time_sync_state_ == TimeSyncRuntimeState::Paused
                                               ? std::string(gps_time_sync_pause_reason_text(last_time_sync_pause_reason_))
                                               : std::string("等待有效 3D Fix");
                            time_sync_state_ = TimeSyncRuntimeState::Syncing;
                            last_time_sync_pause_reason_ = GpsTimeSyncPauseReason::None;
                            last_time_sync_heartbeat_at_ = mono_now;
                            log_resumed = true;
                        } else {
                            time_sync_state_ = TimeSyncRuntimeState::Syncing;
                            if (last_time_sync_heartbeat_at_ == std::chrono::steady_clock::time_point{} ||
                                mono_now - last_time_sync_heartbeat_at_ >= kTimeSyncLogInterval) {
                                last_time_sync_heartbeat_at_ = mono_now;
                                log_heartbeat = true;
                            }
                        }
                    }
                }

                if (log_send_failed) {
                    SPDLOG_WARN("飞控 GPS 校时投递 chrony 失败（将自动重试）: sock_path={} errno={} ({})",
                                config_.fc_gps_time_sync_sock_path, send_errno,
                                std::generic_category().message(send_errno));
                    return;
                }
                if (log_first_sent) {
                    SPDLOG_INFO(
                        "飞控 GPS 校时样本已首次投递至 chrony: sock_path={} offset_ms={:.2f} fix_type={} "
                        "satellites_visible={}",
                        config_.fc_gps_time_sync_sock_path, normalize_log_zero(decision.offset_ms, 2),
                        static_cast<unsigned int>(decision.fix_type),
                        static_cast<unsigned int>(decision.satellites_visible));
                } else if (log_resumed) {
                    SPDLOG_INFO(
                        "飞控 GPS 校时投递已恢复正常: previous_reason={} offset_ms={:.2f} fix_type={} "
                        "satellites_visible={}",
                        resumed_from, normalize_log_zero(decision.offset_ms, 2),
                        static_cast<unsigned int>(decision.fix_type),
                        static_cast<unsigned int>(decision.satellites_visible));
                } else if (log_heartbeat) {
                    SPDLOG_INFO(
                        "飞控 GPS 校时运行正常: offset_ms={:.2f} sent_count={} fix_type={} satellites_visible={}",
                        normalize_log_zero(decision.offset_ms, 2), sent_count,
                        static_cast<unsigned int>(decision.fix_type),
                        static_cast<unsigned int>(decision.satellites_visible));
                }
                if (log_converged) {
                    SPDLOG_INFO("板卡时钟已通过飞控 GPS 收敛对齐: offset_ms={:.2f} fix_type={} satellites_visible={}",
                                normalize_log_zero(decision.offset_ms, 2),
                                static_cast<unsigned int>(decision.fix_type),
                                static_cast<unsigned int>(decision.satellites_visible));
                }
            });
    }

    // 先注册 subscribe_is_connected 再同步当前连接状态，避免建链边沿丢失窗口。
    const auto is_connected_handle = system->subscribe_is_connected([this, generation](bool connected) {
        std::optional<plane::common::Alert> link_alert;
        plane::common::VehicleState monitor_snapshot;
        std::uint64_t new_link_gen = 0;
        {
            std::lock_guard<std::mutex> lock(control_mutex_);
            if (connection_generation_ != generation) {
                return;
            }
            {
                std::unique_lock<std::shared_mutex> cache_lock(cache_mutex_);
                link_alert = update_link_state_locked(connected);
                new_link_gen = link_generation_;
                monitor_snapshot = build_own_state_locked();
            }
            if (!connected && control_gate_ == ControlGate::CheckingHold) {
                if (const auto deadline = manual_takeover_.deadline()) {
                    apply_takeover_result_locked(manual_takeover_.update({}, *deadline));
                }
            }
            manual_takeover_.reset_link();
            last_current_mode_at_ = {};
            apply_takeover_result_locked({});
        }
        {
            std::lock_guard<std::mutex> lock(time_sync_mutex_);
            time_sync_link_generation_ = new_link_gen;
            if (!connected) {
                gps_time_sync_.reset_link();
                time_sync_state_ = TimeSyncRuntimeState::Idle;
                last_time_sync_pause_reason_ = GpsTimeSyncPauseReason::None;
                time_sync_consecutive_sent_ = 0;
                last_time_sync_wait_gps_log_at_ = {};
                last_time_sync_utc_warn_at_ = {};
                last_time_sync_jump_warn_at_ = {};
                last_time_sync_send_warn_at_ = {};
            }
        }
        if (!connected) {
            {
                std::lock_guard<std::mutex> lock(rc_takeover_mutex_);
                rc_smooth_takeover_.reset_link();
                rc_smooth_takeover_event_.reset();
            }
            reset_offboard_state();
            await_hub_.notify_all();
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

    OffboardHandle new_offboard{mavsdk, system, std::move(offboard)};
    OffboardHandle previous_offboard;
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        previous_offboard = std::move(offboard_handle_);
        offboard_handle_ = std::move(new_offboard);
        ++offboard_generation_;
    }
    previous_offboard = {};
    {
        std::lock_guard<std::mutex> lock(plugin_set_mutex_);
        plugins_ = bundle;
        is_connected_handle_ = is_connected_handle;
    }

    std::optional<plane::common::Alert> link_alert;
    plane::common::VehicleState monitor_snapshot;
    std::uint64_t initial_link_gen = 0;
    {
        std::lock_guard<std::mutex> control_lock(control_mutex_);
        last_current_mode_at_ = {};
        const bool connected = system->is_connected();
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        terminal_guidance_message_handle_ = terminal_guidance_handle;
        current_mode_message_handle_ = current_mode_handle;
        rc_channels_message_handle_ = rc_channels_handle;
        gps_raw_int_message_handle_ = gps_raw_int_handle;
        system_time_message_handle_ = system_time_handle;
        terminal_guidance_status_.reset();
        link_alert = update_link_state_locked(connected);
        initial_link_gen = link_generation_;
        monitor_snapshot = build_own_state_locked();
    }
    {
        std::lock_guard<std::mutex> lock(time_sync_mutex_);
        time_sync_link_generation_ = initial_link_gen;
        gps_time_sync_.reset_link();
        time_sync_state_ = TimeSyncRuntimeState::Idle;
        last_time_sync_pause_reason_ = GpsTimeSyncPauseReason::None;
        time_sync_consecutive_sent_ = 0;
    }
    event_bus_.publish(plane::state::events::kOwnStateChanged, monitor_snapshot);
    publish_diagnostic(link_alert);

    bundle->telemetry->subscribe_status_text([this, generation](mavsdk::Telemetry::StatusText value) {
        const std::string type_name(magic_enum::enum_name(value.type));
        std::optional<plane::common::Alert> diagnostic;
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
    bundle->telemetry->subscribe_position([this, generation](mavsdk::Telemetry::Position value) {
        if (connection_generation_ != generation) {
            return;
        }
        OwnMotionState motion;
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            if (!connected_ || connection_generation_ != generation) {
                return;
            }
            const auto now = ManualTakeover::Clock::now();
            cache_.latitude_deg = value.latitude_deg;
            cache_.longitude_deg = value.longitude_deg;
            cache_.relative_altitude_m = value.relative_altitude_m;
            cache_.absolute_altitude_m = value.absolute_altitude_m;
            cache_.position_updated = now;
            cache_.motion_updated = now;
            motion = build_own_motion_state_locked();
        }
        notify_motion_state(motion);
        update_takeover_evidence();
    });
    bundle->telemetry->subscribe_home([this, generation](mavsdk::Telemetry::Position value) {
        if (connection_generation_ != generation) {
            return;
        }
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (!connected_ || connection_generation_ != generation) {
            return;
        }
        cache_.home_latitude_deg = value.latitude_deg;
        cache_.home_longitude_deg = value.longitude_deg;
        cache_.home_relative_altitude_m = value.relative_altitude_m;
        cache_.home_absolute_altitude_m = value.absolute_altitude_m;
    });
    bundle->telemetry->subscribe_attitude_euler([this, generation](mavsdk::Telemetry::EulerAngle value) {
        if (connection_generation_ != generation) {
            return;
        }
        OwnMotionState motion;
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            if (!connected_ || connection_generation_ != generation) {
                return;
            }
            cache_.roll_deg = value.roll_deg;
            cache_.pitch_deg = value.pitch_deg;
            cache_.yaw_deg = value.yaw_deg;
            cache_.motion_updated = ManualTakeover::Clock::now();
            motion = build_own_motion_state_locked();
        }
        notify_motion_state(motion);
    });
    bundle->telemetry->subscribe_attitude_angular_velocity_body(
        [this, generation](mavsdk::Telemetry::AngularVelocityBody value) {
            if (connection_generation_ != generation) {
                return;
            }
            OwnMotionState motion;
            {
                std::unique_lock<std::shared_mutex> lock(cache_mutex_);
                if (!connected_ || connection_generation_ != generation) {
                    return;
                }
                if (std::isfinite(value.roll_rad_s) && std::isfinite(value.pitch_rad_s) &&
                    std::isfinite(value.yaw_rad_s)) {
                    cache_.roll_rate_rad_s = value.roll_rad_s;
                    cache_.pitch_rate_rad_s = value.pitch_rad_s;
                    cache_.yaw_rate_rad_s = value.yaw_rad_s;
                    cache_.body_rate_valid = true;
                    cache_.motion_updated = ManualTakeover::Clock::now();
                    motion = build_own_motion_state_locked();
                } else {
                    return;
                }
            }
            notify_motion_state(motion);
        });
    bundle->telemetry->subscribe_velocity_ned([this, generation](mavsdk::Telemetry::VelocityNed value) {
        if (connection_generation_ != generation) {
            return;
        }
        OwnMotionState motion;
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            if (!connected_ || connection_generation_ != generation) {
                return;
            }
            cache_.vn_m_s = value.north_m_s;
            cache_.ve_m_s = value.east_m_s;
            cache_.vd_m_s = value.down_m_s;
            cache_.motion_updated = ManualTakeover::Clock::now();
            motion = build_own_motion_state_locked();
        }
        notify_motion_state(motion);
    });
    bundle->telemetry->subscribe_fixedwing_metrics([this, generation](mavsdk::Telemetry::FixedwingMetrics value) {
        if (connection_generation_ != generation) {
            return;
        }
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (!connected_ || connection_generation_ != generation) {
            return;
        }
        cache_.airspeed_m_s = value.airspeed_m_s;
    });
    bundle->telemetry->subscribe_battery([this, generation](mavsdk::Telemetry::Battery value) {
        if (connection_generation_ != generation) {
            return;
        }
        std::optional<plane::common::VehicleState> monitor_snapshot;
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            if (!connected_ || connection_generation_ != generation) {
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
    bundle->telemetry->subscribe_flight_mode([this, generation](mavsdk::Telemetry::FlightMode value) {
        on_flight_mode_observed(generation, value, /*from_current_mode=*/false);
    });
    if (config_.fc_rc_smooth_takeover_enabled) {
        bundle->telemetry->subscribe_rc_status([this, generation](mavsdk::Telemetry::RcStatus value) {
            if (!connected_ || connection_generation_ != generation) {
                return;
            }
            if (value.was_available_once && !value.is_available) {
                bool had_state = false;
                {
                    std::lock_guard<std::mutex> lock(rc_takeover_mutex_);
                    had_state = rc_smooth_takeover_.state() != RcSwitchState::Unknown ||
                                rc_smooth_takeover_.band() != RcThreePosBand::Unknown;
                    rc_smooth_takeover_.reset_signal();
                }
                if (had_state) {
                    SPDLOG_WARN("飞控遥控器信号丢失，已重置平滑接管通道基线（恢复后重新建基线防误触）");
                }
            }
        });
    }
    bundle->telemetry->subscribe_armed([this, generation](bool value) {
        std::optional<plane::common::Alert> diagnostic;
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
    bundle->telemetry->subscribe_landed_state([this, generation](mavsdk::Telemetry::LandedState value) {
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
    bundle->telemetry->subscribe_in_air([this, generation](bool value) {
        if (connection_generation_ != generation) {
            return;
        }
        std::optional<plane::common::Alert> diagnostic;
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
    bundle->mission->subscribe_mission_progress([this, generation](mavsdk::Mission::MissionProgress value) {
        if (connection_generation_ != generation) {
            return;
        }
        {
            std::unique_lock<std::shared_mutex> lock(cache_mutex_);
            if (!connected_ || connection_generation_ != generation) {
                return;
            }
            cache_.mission_current = value.current;
            cache_.mission_total = value.total;
            cache_.mission_progress_updated = ManualTakeover::Clock::now();
        }
        SPDLOG_INFO("飞控航点进度更新：current={} total={}", value.current, value.total);
        update_takeover_evidence();
    });

    SPDLOG_INFO("飞控系统已接入: system_id={} connected={}", system->get_system_id(), connected_ ? "true" : "false");
    SPDLOG_INFO("末制导状态订阅已建立: payload_type={}", terminal_protocol::kStatusPayloadType);
    request_landed_state_stream_if_needed();
    request_motion_telemetry_rates_if_needed();
    refresh_flight_control_params_cache_if_needed();
}

void FlightControlModule::detach_system() {
    std::shared_ptr<const PluginSet> plugins;
    mavsdk::System::IsConnectedHandle is_connected_handle{};
    {
        std::lock_guard<std::mutex> lock(plugin_set_mutex_);
        plugins = std::move(plugins_);
        is_connected_handle = is_connected_handle_;
        is_connected_handle_ = {};
    }

    mavsdk::MavlinkPassthrough::MessageHandle terminal_guidance_handle;
    mavsdk::MavlinkPassthrough::MessageHandle current_mode_handle;
    mavsdk::MavlinkPassthrough::MessageHandle rc_channels_handle;
    mavsdk::MavlinkPassthrough::MessageHandle gps_raw_int_handle;
    mavsdk::MavlinkPassthrough::MessageHandle system_time_handle;
    std::optional<plane::common::Alert> link_alert;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        ++connection_generation_;
        {
            std::unique_lock<std::shared_mutex> cache_lock(cache_mutex_);
            link_alert = update_link_state_locked(false);
            terminal_guidance_handle = terminal_guidance_message_handle_;
            terminal_guidance_message_handle_ = {};
            current_mode_handle = current_mode_message_handle_;
            current_mode_message_handle_ = {};
            rc_channels_handle = rc_channels_message_handle_;
            rc_channels_message_handle_ = {};
            gps_raw_int_handle = gps_raw_int_message_handle_;
            gps_raw_int_message_handle_ = {};
            system_time_handle = system_time_message_handle_;
            system_time_message_handle_ = {};
            terminal_guidance_status_.reset();
        }
        if (control_gate_ == ControlGate::CheckingHold) {
            if (const auto deadline = manual_takeover_.deadline()) {
                apply_takeover_result_locked(manual_takeover_.update({}, *deadline));
            }
        }
        manual_takeover_.reset_link();
        last_current_mode_at_ = {};
        apply_takeover_result_locked({});
    }
    {
        std::lock_guard<std::mutex> lock(rc_takeover_mutex_);
        rc_smooth_takeover_.reset_link();
        rc_smooth_takeover_event_.reset();
    }
    await_hub_.notify_all();
    publish_diagnostic(link_alert);
    if (plugins && plugins->system && is_connected_handle.valid()) {
        plugins->system->unsubscribe_is_connected(is_connected_handle);
    }
    if (plugins && plugins->passthrough && terminal_guidance_handle.valid()) {
        plugins->passthrough->unsubscribe_message(MAVLINK_MSG_ID_TUNNEL, terminal_guidance_handle);
    }
    if (plugins && plugins->passthrough && current_mode_handle.valid()) {
        plugins->passthrough->unsubscribe_message(MAVLINK_MSG_ID_CURRENT_MODE, current_mode_handle);
    }
    if (plugins && plugins->passthrough && rc_channels_handle.valid()) {
        plugins->passthrough->unsubscribe_message(MAVLINK_MSG_ID_RC_CHANNELS, rc_channels_handle);
    }
    if (plugins && plugins->passthrough && gps_raw_int_handle.valid()) {
        plugins->passthrough->unsubscribe_message(MAVLINK_MSG_ID_GPS_RAW_INT, gps_raw_int_handle);
    }
    if (plugins && plugins->passthrough && system_time_handle.valid()) {
        plugins->passthrough->unsubscribe_message(MAVLINK_MSG_ID_SYSTEM_TIME, system_time_handle);
    }
    // 退订回调后再重置校时状态机与连接代次，杜绝旧连接在途回调回写陈旧 GPS Fix。
    {
        std::lock_guard<std::mutex> lock(time_sync_mutex_);
        ++time_sync_link_generation_;
        gps_time_sync_.reset_link();
        time_sync_state_ = TimeSyncRuntimeState::Idle;
        last_time_sync_pause_reason_ = GpsTimeSyncPauseReason::None;
        time_sync_consecutive_sent_ = 0;
        last_time_sync_heartbeat_at_ = {};
        last_time_sync_wait_gps_log_at_ = {};
        last_time_sync_utc_warn_at_ = {};
        last_time_sync_jump_warn_at_ = {};
        last_time_sync_send_warn_at_ = {};
    }
    OffboardHandle old_offboard;
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        offboard_active_ = false;
        offboard_start_attempted_ = false;
        offboard_handover_ = false;
        offboard_started_at_ = {};
        offboard_setpoint_kind_ = OffboardSetpointKind::None;
        acceleration_setpoint_.reset();
        ++offboard_generation_;
        old_offboard = std::move(offboard_handle_);
    }
    // 锁外按成员逆序析构 Offboard 再释放 Mavsdk，避免在 offboard_mutex_ 内触发 MAVSDK 回调死锁。
    old_offboard = {};
    invalidate_flight_control_params_cache("飞控系统已移除");
    plane::common::VehicleState monitor_snapshot;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        cache_.flight_mode = mavsdk::Telemetry::FlightMode::Unknown;
        cache_.armed = false;
        cache_.in_air = false;
        cache_.mission_current = 0;
        cache_.mission_total = 0;
        cache_.position_updated = {};
        cache_.motion_updated = {};
        cache_.body_rate_valid = false;
        cache_.mission_progress_updated = {};
        cache_.last_alert_status_text_type.clear();
        cache_.last_alert_status_text.clear();
        cache_.last_alert_status_text_ms = 0;
        monitor_snapshot = build_own_state_locked();
    }
    event_bus_.publish(plane::state::events::kOwnStateChanged, monitor_snapshot);
    if (plugins && plugins->system) {
        SPDLOG_INFO("飞控系统已移除");
    }
}

std::optional<plane::common::Alert> FlightControlModule::update_link_state_locked(bool connected) {
    auto diagnostic = diagnostics_.link(connection_generation_.load(), connected);
    if (connected_ == connected) {
        return diagnostic;
    }
    connected_ = connected;
    if (!connected) {
        terminal_guidance_status_.reset();
        cache_.flight_mode = mavsdk::Telemetry::FlightMode::Unknown;
        cache_.armed = false;
        cache_.in_air = false;
        cache_.mission_current = 0;
        cache_.mission_total = 0;
        cache_.position_updated = {};
        cache_.motion_updated = {};
        cache_.body_rate_valid = false;
        cache_.mission_progress_updated = {};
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
    current_mode_rate_requested_ = false;
    rc_channels_rate_requested_ = false;
    raw_unused_streams_suppressed_ = false;
    last_gps_time_sync_rate_request_ = {};
    system_time_rate_configured_ = false;
    gps_raw_rate_configured_ = false;
    gps_time_sync_rates_logged_ = false;
    return diagnostic;
}

void FlightControlModule::request_landed_state_stream_if_needed() {
    auto plugins = current_plugins();
    if (!plugins || !plugins->telemetry) {
        return;
    }
    const auto now = ManualTakeover::Clock::now();
    std::uint64_t generation = 0;
    std::uint64_t link_gen = 0;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (!running_ || !connected_ || self_check_action_) {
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
    plugins->telemetry->set_rate_landed_state_async(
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
    auto plugins = current_plugins();
    if (!plugins || !plugins->telemetry) {
        return;
    }
    const auto now = ManualTakeover::Clock::now();
    std::uint64_t generation = 0;
    std::uint64_t link_gen = 0;
    bool need_position = false;
    bool need_attitude = false;
    bool need_unused_suppression = false;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (!running_ || !connected_ || self_check_action_) {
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
                                            (need_unused_suppression ? 10U : 0U);
    }

    const int configured_rate_hz = config_.fc_telemetry_rate_hz;
    const int attitude_rate_hz = plane::core::effective_fc_attitude_rate_hz(config_);
    const double rate_hz = static_cast<double>(configured_rate_hz);
    const double attitude_hz = static_cast<double>(attitude_rate_hz);
    auto make_motion_callback = [this, generation, link_gen, configured_rate_hz, attitude_rate_hz](
                                    const char* stream_name, int requested_rate_hz, bool FlightControlModule::*flag) {
        return [this, generation, link_gen, configured_rate_hz, attitude_rate_hz, stream_name, requested_rate_hz,
                flag](mavsdk::Telemetry::Result result) {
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
                SPDLOG_WARN("请求飞控 {} 遥测速率失败: rate_hz={} ({})", stream_name, requested_rate_hz,
                            result_text(result));
                return;
            }
            if (all_configured) {
                SPDLOG_INFO(
                    "飞控运动遥测速率已设置: telemetry_rate_hz={} attitude_rate_hz={} "
                    "(position, velocity_ned, attitude_euler, angular_velocity_body)",
                    configured_rate_hz, attitude_rate_hz);
            }
        };
    };

    // MAVSDK 的 subscribe_position 与 subscribe_velocity_ned 均由 GLOBAL_POSITION_INT (33) 解码，
    // 仅请求一次 set_rate_position_async 即可同时驱动位置与速度遥测。
    if (need_position) {
        plugins->telemetry->set_rate_position_async(
            rate_hz, make_motion_callback("position", configured_rate_hz, &FlightControlModule::position_rate_configured_));
    }
    if (need_attitude) {
        plugins->telemetry->set_rate_attitude_euler_async(
            attitude_hz,
            make_motion_callback("attitude_euler", attitude_rate_hz, &FlightControlModule::attitude_rate_configured_));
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

    plugins->telemetry->set_rate_fixedwing_metrics_async(kFixedwingMetricsRateHz, make_aux_callback("VFR_HUD"));
    plugins->telemetry->set_rate_imu_async(kDisableStreamRateHz, make_aux_callback("HIGHRES_IMU"));
    plugins->telemetry->set_rate_attitude_quaternion_async(kDisableStreamRateHz,
                                                           make_aux_callback("ATTITUDE_QUATERNION"));
    plugins->telemetry->set_rate_position_velocity_ned_async(kDisableStreamRateHz,
                                                             make_aux_callback("LOCAL_POSITION_NED"));
    plugins->telemetry->set_rate_odometry_async(kDisableStreamRateHz, make_aux_callback("ODOMETRY"));
    plugins->telemetry->set_rate_altitude_async(kDisableStreamRateHz, make_aux_callback("ALTITUDE"));
    plugins->telemetry->set_rate_scaled_imu_async(kDisableStreamRateHz, make_aux_callback("SCALED_IMU"));
    plugins->telemetry->set_rate_raw_imu_async(kDisableStreamRateHz, make_aux_callback("RAW_IMU"));
    plugins->telemetry->set_rate_actuator_control_target_async(kDisableStreamRateHz,
                                                               make_aux_callback("ACTUATOR_CONTROL_TARGET"));
    plugins->telemetry->set_rate_actuator_output_status_async(kDisableStreamRateHz,
                                                              make_aux_callback("ACTUATOR_OUTPUT_STATUS"));
}

void FlightControlModule::on_flight_mode_observed(std::uint64_t generation, mavsdk::Telemetry::FlightMode value,
                                                  bool from_current_mode) {
    mavsdk::Telemetry::FlightMode previous = mavsdk::Telemetry::FlightMode::Unknown;
    std::optional<plane::common::Alert> diagnostic;
    bool entered_takeover = false;
    bool activated_current_mode = false;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (!connected_ || connection_generation_ != generation) {
            return;
        }
        const auto now = ManualTakeover::Clock::now();
        if (from_current_mode) {
            activated_current_mode = (last_current_mode_at_ == ManualTakeover::Clock::time_point{});
            last_current_mode_at_ = now;
        } else if (last_current_mode_at_ != ManualTakeover::Clock::time_point{} &&
                   now - last_current_mode_at_ < kCurrentModeFreshness) {
            return;
        }
        // 先完成接管判定并切换 control_gate_，再对外更新 cache_.flight_mode，消除门控未关先读到新模式的竞态。
        entered_takeover =
            apply_takeover_result_locked(manual_takeover_.observe(value, takeover_evidence_locked(), now));
        {
            std::unique_lock<std::shared_mutex> cache_lock(cache_mutex_);
            previous = cache_.flight_mode;
            cache_.flight_mode = value;
            cache_.mode_updated = now;
            diagnostic = diagnostics_.flight_mode(generation, std::string(magic_enum::enum_name(value)));
        }
    }
    if (entered_takeover) {
        await_hub_.notify_all();
    }
    if (activated_current_mode) {
        SPDLOG_INFO("飞控 CURRENT_MODE 模式通道已激活");
    }
    if (value != previous) {
        SPDLOG_INFO("飞控飞行模式变化: previous={} value={}", magic_enum::enum_name(previous),
                    magic_enum::enum_name(value));
    }
    publish_diagnostic(diagnostic);
}

void FlightControlModule::request_current_mode_stream_if_needed() {
    auto plugins = current_plugins();
    if (!plugins || !plugins->passthrough) {
        return;
    }
    std::uint64_t generation = 0;
    std::uint64_t link_gen = 0;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (!running_ || !connected_ || self_check_action_ || current_mode_rate_requested_ ||
            pending_telemetry_rate_requests_ != 0) {
            return;
        }
        current_mode_rate_requested_ = true;
        generation = connection_generation_.load();
        link_gen = link_generation_;
    }
    const auto& link = plugins->passthrough;
    mavsdk::MavlinkPassthrough::CommandLong command{};
    command.target_sysid = link->get_target_sysid();
    command.target_compid = link->get_target_compid();
    command.command = MAV_CMD_SET_MESSAGE_INTERVAL;
    command.param1 = static_cast<float>(MAVLINK_MSG_ID_CURRENT_MODE);
    command.param2 = kCurrentModeIntervalUs;
    const auto result = link->send_command_long(command);
    bool interrupted_by_self_check = false;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (!running_ || !connected_ || connection_generation_ != generation || link_generation_ != link_gen) {
            return;
        }
        if (result != mavsdk::MavlinkPassthrough::Result::Success && self_check_action_) {
            current_mode_rate_requested_ = false;
            interrupted_by_self_check = true;
        }
    }
    if (interrupted_by_self_check) {
        return;
    }
    if (result == mavsdk::MavlinkPassthrough::Result::Success) {
        SPDLOG_INFO("飞控机载链路 CURRENT_MODE 遥测速率已设置: current_mode_rate_hz={}", kCurrentModeRateHz);
    } else {
        SPDLOG_DEBUG("设置飞控机载链路 CURRENT_MODE 遥测速率未生效: current_mode_rate_hz={} ({})",
                     kCurrentModeRateHz, result_text(result));
    }
}

void FlightControlModule::request_rc_channels_stream_if_needed() {
    if (!config_.fc_rc_smooth_takeover_enabled) {
        return;
    }
    auto plugins = current_plugins();
    if (!plugins || !plugins->passthrough) {
        return;
    }
    std::uint64_t generation = 0;
    std::uint64_t link_gen = 0;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (!running_ || !connected_ || self_check_action_ || rc_channels_rate_requested_ ||
            pending_telemetry_rate_requests_ != 0) {
            return;
        }
        rc_channels_rate_requested_ = true;
        generation = connection_generation_.load();
        link_gen = link_generation_;
    }
    const auto& link = plugins->passthrough;
    mavsdk::MavlinkPassthrough::CommandLong command{};
    command.target_sysid = link->get_target_sysid();
    command.target_compid = link->get_target_compid();
    command.command = MAV_CMD_SET_MESSAGE_INTERVAL;
    command.param1 = static_cast<float>(MAVLINK_MSG_ID_RC_CHANNELS);
    command.param2 = kRcChannelsIntervalUs;
    const auto result = link->send_command_long(command);
    bool interrupted_by_self_check = false;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (!running_ || !connected_ || connection_generation_ != generation || link_generation_ != link_gen) {
            return;
        }
        if (result != mavsdk::MavlinkPassthrough::Result::Success && self_check_action_) {
            rc_channels_rate_requested_ = false;
            interrupted_by_self_check = true;
        }
    }
    if (interrupted_by_self_check) {
        return;
    }
    if (result == mavsdk::MavlinkPassthrough::Result::Success) {
        SPDLOG_INFO("飞控机载链路 RC_CHANNELS 遥测速率已设置: rc_channels_rate_hz={} channel={} high_us={} low_us={}",
                    kRcChannelsRateHz, config_.fc_rc_smooth_takeover_channel, config_.fc_rc_smooth_takeover_high_us,
                    config_.fc_rc_smooth_takeover_low_us);
    } else {
        SPDLOG_WARN("设置飞控机载链路 RC_CHANNELS 遥测速率未生效: rc_channels_rate_hz={} ({})", kRcChannelsRateHz,
                    result_text(result));
    }
}

bool FlightControlModule::gps_time_sync_active() const {
    return config_.fc_gps_time_sync_enabled && !config_.is_sim;
}

void FlightControlModule::request_gps_time_sync_streams_if_needed() {
    if (!gps_time_sync_active()) {
        return;
    }
    auto plugins = current_plugins();
    if (!plugins || !plugins->telemetry) {
        return;
    }
    const auto now = ManualTakeover::Clock::now();
    std::uint64_t generation = 0;
    std::uint64_t link_gen = 0;
    bool need_system_time = false;
    bool need_gps_raw = false;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        // 排在冗余高频流裁剪完成后再请求，避免低波特率链路建连初期拥塞。
        if (!running_ || !connected_ || self_check_action_ || !raw_unused_streams_suppressed_ ||
            pending_telemetry_rate_requests_ != 0) {
            return;
        }
        need_system_time = !system_time_rate_configured_;
        need_gps_raw = !gps_raw_rate_configured_;
        if (!need_system_time && !need_gps_raw) {
            return;
        }
        if (last_gps_time_sync_rate_request_ != ManualTakeover::Clock::time_point{} &&
            now - last_gps_time_sync_rate_request_ < kGpsTimeSyncRateRetryInterval) {
            return;
        }
        last_gps_time_sync_rate_request_ = now;
        generation = connection_generation_.load();
        link_gen = link_generation_;
        pending_telemetry_rate_requests_ +=
            static_cast<std::size_t>(need_system_time) + static_cast<std::size_t>(need_gps_raw);
    }

    const int system_time_rate_hz = config_.fc_gps_time_sync_rate_hz;
    auto make_callback = [this, generation, link_gen, system_time_rate_hz](
                             const char* stream_name, int requested_rate_hz, bool FlightControlModule::*flag) {
        return [this, generation, link_gen, system_time_rate_hz, stream_name, requested_rate_hz,
                flag](mavsdk::Telemetry::Result result) {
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
                    if (system_time_rate_configured_ && gps_raw_rate_configured_ && !gps_time_sync_rates_logged_) {
                        gps_time_sync_rates_logged_ = true;
                        all_configured = true;
                    }
                }
            }
            if (result != mavsdk::Telemetry::Result::Success) {
                SPDLOG_WARN("请求飞控 {} 校时遥测流速率失败（5 s 后重试）: rate_hz={} ({})", stream_name,
                            requested_rate_hz, result_text(result));
                return;
            }
            if (all_configured) {
                SPDLOG_INFO("飞控 GPS 校时遥测流速率已设置: system_time_rate_hz={} gps_raw_int_rate_hz={}",
                            system_time_rate_hz, kGpsTimeSyncFixRateHz);
            }
        };
    };

    if (need_system_time) {
        plugins->telemetry->set_rate_unix_epoch_time_async(
            static_cast<double>(system_time_rate_hz),
            make_callback("SYSTEM_TIME", system_time_rate_hz, &FlightControlModule::system_time_rate_configured_));
    }
    if (need_gps_raw) {
        plugins->telemetry->set_rate_raw_gps_async(
            static_cast<double>(kGpsTimeSyncFixRateHz),
            make_callback("GPS_RAW_INT", kGpsTimeSyncFixRateHz, &FlightControlModule::gps_raw_rate_configured_));
    }
}

void FlightControlModule::suppress_raw_unused_streams_if_needed() {
    auto plugins = current_plugins();
    if (!plugins || !plugins->passthrough) {
        return;
    }
    std::uint64_t generation = 0;
    std::uint64_t link_gen = 0;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (!connected_ || self_check_action_ || raw_unused_streams_suppressed_ ||
            !position_rate_configured_ || !attitude_rate_configured_ || !telemetry_unused_rates_requested_ ||
            pending_telemetry_rate_requests_ != 0) {
            return;
        }
        raw_unused_streams_suppressed_ = true;
        generation = connection_generation_.load();
        link_gen = link_generation_;
    }
    const auto& link = plugins->passthrough;

    // GPS_RAW_INT (24) 在 MAVSDK TelemetryImpl 内与 _gps_info_rate_hz (默认 0.0) 取 std::max，
    // 经 set_rate_raw_gps_async(-1.0) 会被夹断为 0.0（恢复默认速率）；其余 6 项在 Telemetry 插件中
    // 无独立速率接口。统一通过 MavlinkPassthrough::send_command_long 经由 MAVSDK 命令队列发送
    // MAV_CMD_SET_MESSAGE_INTERVAL，确保飞控返回的 COMMAND_ACK 被正常匹配消费。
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
    const bool keep_gps_raw_int = gps_time_sync_active();
    bool interrupted_by_self_check = false;
    bool aborted_by_link = false;
    std::size_t accepted_count = 0;
    std::size_t rejected_count = 0;
    for (const std::uint16_t msgid : kSuppressedMsgIds) {
        if (keep_gps_raw_int && msgid == MAVLINK_MSG_ID_GPS_RAW_INT) {
            continue;
        }
        {
            std::shared_lock<std::shared_mutex> lock(cache_mutex_);
            if (!running_ || !connected_ || connection_generation_ != generation || link_generation_ != link_gen) {
                aborted_by_link = true;
                break;
            }
            if (self_check_action_) {
                interrupted_by_self_check = true;
                break;
            }
        }
        mavsdk::MavlinkPassthrough::CommandLong command{};
        command.target_sysid = target_system_id;
        command.target_compid = target_component_id;
        command.command = MAV_CMD_SET_MESSAGE_INTERVAL;
        command.param1 = static_cast<float>(msgid);
        command.param2 = kDisableMessageIntervalUs;
        const auto result = link->send_command_long(command);
        if (result == mavsdk::MavlinkPassthrough::Result::Success) {
            ++accepted_count;
            continue;
        }
        ++rejected_count;
        SPDLOG_DEBUG("裁剪飞控机载链路遥测流未生效: msgid={} ({})", msgid, result_text(result));
        if (result == mavsdk::MavlinkPassthrough::Result::ConnectionError ||
            result == mavsdk::MavlinkPassthrough::Result::CommandNoSystem ||
            result == mavsdk::MavlinkPassthrough::Result::CommandTimeout) {
            aborted_by_link = true;
            break;
        }
    }
    if (interrupted_by_self_check) {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (running_ && connected_ && connection_generation_ == generation && link_generation_ == link_gen) {
            raw_unused_streams_suppressed_ = false;
        }
        return;
    }
    if (aborted_by_link) {
        return;
    }
    SPDLOG_INFO("飞控机载链路冗余高频遥测流裁剪已下发（成功 {} 项，未生效 {} 项）", accepted_count, rejected_count);
}

void FlightControlModule::invalidate_flight_control_params_cache(const std::string& reason) {
    std::lock_guard<std::mutex> lock(flight_control_params_mutex_);
    flight_control_params_ready_ = false;
    flight_control_params_link_generation_ = 0;
    flight_control_params_error_ = reason;
    last_flight_control_params_attempt_ms_ = 0;
}

void FlightControlModule::refresh_flight_control_params_cache_if_needed() {
    auto plugins = current_plugins();
    if (!running_ || !connected_ || !plugins || !plugins->param) {
        return;
    }
    std::uint64_t generation = 0;
    std::uint64_t link_gen = 0;
    {
        std::shared_lock<std::shared_mutex> lock(cache_mutex_);
        if (!running_ || !connected_ || self_check_action_) {
            return;
        }
        generation = connection_generation_.load();
        link_gen = link_generation_;
    }

    const std::int64_t now = now_ms();
    {
        std::lock_guard<std::mutex> lock(flight_control_params_mutex_);
        if ((flight_control_params_ready_ && flight_control_params_link_generation_ == link_gen) ||
            (last_flight_control_params_attempt_ms_ > 0 &&
             now - last_flight_control_params_attempt_ms_ < kFlightControlParamsRetryIntervalMs)) {
            return;
        }
        last_flight_control_params_attempt_ms_ = now;
    }

    std::string error;
    bool aborted_by_state = false;
    auto still_valid = [&]() {
        std::shared_lock<std::shared_mutex> lock(cache_mutex_);
        return running_ && connected_ && !self_check_action_ && connection_generation_ == generation &&
               link_generation_ == link_gen;
    };
    auto read_positive = [&](const char* name, double& out) {
        if (!still_valid()) {
            aborted_by_state = true;
            error = "读取 PX4 参数期间飞控连接中断或进入自检/停机";
            return false;
        }
        const auto [result, value] = plugins->param->get_param_float(name);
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
    if (ok && !still_valid()) {
        ok = false;
        aborted_by_state = true;
        error = "读取 PX4 参数期间飞控连接变化或停机";
    }
    if (aborted_by_state) {
        std::lock_guard<std::mutex> lock(flight_control_params_mutex_);
        if (running_ && connected_) {
            // 自检中断后允许下次立即重试。
            last_flight_control_params_attempt_ms_ = 0;
        }
        return;
    }
    {
        std::shared_lock<std::shared_mutex> cache_lock(cache_mutex_);
        const bool link_matches =
            running_ && connected_ && connection_generation_ == generation && link_generation_ == link_gen;
        std::lock_guard<std::mutex> lock(flight_control_params_mutex_);
        if (ok && link_matches) {
            flight_control_params_cache_ = value;
            flight_control_params_ready_ = true;
            flight_control_params_link_generation_ = link_gen;
            flight_control_params_error_.clear();
        } else if (link_matches) {
            flight_control_params_ready_ = false;
            flight_control_params_link_generation_ = 0;
            flight_control_params_error_ = error;
        } else {
            return;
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

plane::common::VehicleState FlightControlModule::build_own_state_locked() const {
    plane::common::VehicleState state;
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

plane::common::VehicleState FlightControlModule::own_state() const {
    std::shared_lock<std::shared_mutex> lock(cache_mutex_);
    return build_own_state_locked();
}

OwnMotionState FlightControlModule::build_own_motion_state_locked() const {
    OwnMotionState motion;
    motion.connected = connected_;
    motion.in_air = cache_.in_air;
    motion.position_valid = connected_ && cache_.position_updated != ManualTakeover::Clock::time_point{};
    motion.geoPos.latitude = cache_.latitude_deg;
    motion.geoPos.longitude = cache_.longitude_deg;
    motion.geoPos.height = cache_.relative_altitude_m;
    motion.geoPos.altitude = cache_.absolute_altitude_m;
    motion.vn_m_s = cache_.vn_m_s;
    motion.ve_m_s = cache_.ve_m_s;
    motion.vd_m_s = cache_.vd_m_s;
    motion.roll_deg = cache_.roll_deg;
    motion.pitch_deg = cache_.pitch_deg;
    motion.yaw_deg = cache_.yaw_deg;
    motion.roll_rate_rad_s = cache_.roll_rate_rad_s;
    motion.pitch_rate_rad_s = cache_.pitch_rate_rad_s;
    motion.yaw_rate_rad_s = cache_.yaw_rate_rad_s;
    motion.body_rate_valid = cache_.body_rate_valid;
    motion.receive_time_s =
        cache_.motion_updated != ManualTakeover::Clock::time_point{}
            ? std::chrono::duration<double>(cache_.motion_updated.time_since_epoch()).count()
            : 0.0;
    return motion;
}

OwnMotionState FlightControlModule::own_motion_state() const {
    std::shared_lock<std::shared_mutex> lock(cache_mutex_);
    return build_own_motion_state_locked();
}

void FlightControlModule::set_motion_state_listener(std::function<void(const OwnMotionState&)> listener) {
    std::lock_guard<std::mutex> lock(motion_listener_mutex_);
    motion_state_listener_ = std::move(listener);
}

void FlightControlModule::notify_motion_state(const OwnMotionState& motion) const {
    std::function<void(const OwnMotionState&)> listener;
    {
        std::lock_guard<std::mutex> lock(motion_listener_mutex_);
        listener = motion_state_listener_;
    }
    if (listener) {
        listener(motion);
    }
}

void FlightControlModule::offboard_loop() {
    while (running_) {
        std::this_thread::sleep_for(std::chrono::milliseconds(kOffboardIntervalMs));
        if (!running_) {
            break;
        }
        OffboardHandle handle;
        OffboardSetpointKind kind = OffboardSetpointKind::None;
        mavsdk::Offboard::VelocityNedYaw velocity{};
        std::optional<mavsdk::Offboard::AccelerationNed> acceleration;
        mavsdk::Offboard::Attitude attitude{};
        {
            std::lock_guard<std::mutex> lock(offboard_mutex_);
            if (!offboard_active_ || !offboard_handle_.offboard || !connected_ || !control_can_advance()) {
                continue;
            }
            handle = offboard_handle_;
            kind = offboard_setpoint_kind_;
            velocity = velocity_setpoint_;
            acceleration = acceleration_setpoint_;
            attitude = attitude_setpoint_;
        }
        if (kind == OffboardSetpointKind::VelocityNed) {
            report_offboard_result("Offboard 速度", send_velocity_setpoint_on(handle.offboard, velocity, acceleration));
        } else if (kind == OffboardSetpointKind::Attitude) {
            report_offboard_result("Offboard Attitude", handle.offboard->set_attitude(attitude));
        }
    }
}

std::shared_ptr<const FlightControlModule::PluginSet> FlightControlModule::ensure_connected_plugins(
    std::string& error, const std::string& operation, bool bypass_control_gate) {
    if (!bypass_control_gate && !wait_for_control(error)) {
        return nullptr;
    }
    auto plugins = current_plugins();
    if (!plugins || !plugins->system || !plugins->action || !plugins->mission || !connected_) {
        error = "飞控未连接";
        report_command_failed("下发飞控" + operation + " 失败: " + error);
        return nullptr;
    }
    return plugins;
}

bool FlightControlModule::arm(std::string& error) {
    auto plugins = ensure_connected_plugins(error, "Arm");
    if (!plugins) {
        return false;
    }
    report_command_started("Arm");
    const auto result = await_action_result(
        [action = plugins->action](mavsdk::Action::ResultCallback cb) { action->arm_async(std::move(cb)); });
    if (result != mavsdk::Action::Result::Success) {
        error = "下发飞控Arm 失败: " + result_text(result);
        report_command_failed(error);
        return false;
    }
    SPDLOG_INFO("下发飞控指令成功: 解锁（Arm）");
    return true;
}

bool FlightControlModule::disarm(std::string& error) {
    auto plugins = ensure_connected_plugins(error, "Disarm", /*bypass_control_gate=*/true);
    if (!plugins) {
        return false;
    }
    report_command_started("Disarm");
    const auto result = await_action_result(
        [action = plugins->action](mavsdk::Action::ResultCallback cb) { action->disarm_async(std::move(cb)); },
        /*allow_when_canceled=*/false, /*bypass_takeover=*/true);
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
    auto plugins = current_plugins();
    std::shared_ptr<mavsdk::MavlinkPassthrough> link;
    std::string failed_report;
    {
        std::unique_lock<std::shared_mutex> lock(cache_mutex_);
        if (self_check_action_) {
            error = "自检飞控指令仍在下发";
            failed_report = error;
        } else if (!plugins || !plugins->passthrough) {
            error = "飞控未连接";
            if (!active || active->load()) {
                failed_report = std::string(arming ? "飞控自检解锁未能下发: " : "飞控自检上锁未能下发: ") + error;
            }
        } else {
            SelfCheckAction action{expected.link_generation, expected.flight_mode, arming, active, false, {}};
            error = self_check_action_error_locked(action);
            if (!error.empty()) {
                if (!active || active->load()) {
                    failed_report =
                        std::string(arming ? "飞控自检解锁未能下发: " : "飞控自检上锁未能下发: ") + error;
                }
            } else {
                link = plugins->passthrough;
                self_check_action_ = std::move(action);
            }
        }
    }
    if (!link) {
        if (!failed_report.empty()) {
            report_command_failed(failed_report);
        }
        return SelfCheckArmResult::Rejected;
    }

    struct SelfCheckGuard {
        std::shared_mutex& mutex;
        std::optional<SelfCheckAction>& slot;
        bool active = true;
        ~SelfCheckGuard() {
            if (!active) return;
            std::unique_lock<std::shared_mutex> lock(mutex);
            slot.reset();
        }
    } guard{cache_mutex_, self_check_action_};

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
        guard.active = false;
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
    if (!status.connected) {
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
    if (message.msgid == MAVLINK_MSG_ID_COMMAND_LONG || message.msgid == MAVLINK_MSG_ID_COMMAND_INT) {
        const auto command = message.msgid == MAVLINK_MSG_ID_COMMAND_LONG
                                 ? mavlink_msg_command_long_get_command(&message)
                                 : mavlink_msg_command_int_get_command(&message);
        if (command == MAV_CMD_DO_FLIGHTTERMINATION) {
            return true;
        }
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
        // StopMotor（含强制上锁 param2=21196）与非自检 Disarm（param1=0）为第一优先级，不受控制门控拦截。
        return *arm_param == 0.0F || control_can_advance();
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
    if (!std::isfinite(height_m) || height_m <= 0.0F) {
        error = "起飞高度必须为有限正数";
        report_command_failed("下发飞控Takeoff 失败: " + error);
        return false;
    }
    auto plugins = ensure_connected_plugins(error, "SetTakeoffAltitude");
    if (!plugins) {
        return false;
    }
    report_command_started("SetTakeoffAltitude（height_m=" + std::to_string(height_m) + "）");
    const auto set_result = await_action_result([action = plugins->action, height_m](mavsdk::Action::ResultCallback cb) {
        action->set_takeoff_altitude_async(height_m, std::move(cb));
    });
    if (set_result != mavsdk::Action::Result::Success) {
        error = "下发飞控SetTakeoffAltitude 失败: " + result_text(set_result);
        report_command_failed(error);
        return false;
    }
    plugins = ensure_connected_plugins(error, "Takeoff");
    if (!plugins || !expect_action(ManualTakeover::Action::Takeoff, error)) {
        return false;
    }
    report_command_started("Takeoff（height_m=" + std::to_string(height_m) + "）");
    const auto takeoff_result = await_action_result(
        [action = plugins->action](mavsdk::Action::ResultCallback cb) { action->takeoff_async(std::move(cb)); });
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
    auto plugins = ensure_connected_plugins(error, "Land");
    if (!plugins || !expect_action(ManualTakeover::Action::Land, error)) {
        return false;
    }
    report_command_started("Land");
    const auto result = await_action_result(
        [action = plugins->action](mavsdk::Action::ResultCallback cb) { action->land_async(std::move(cb)); });
    if (result != mavsdk::Action::Result::Success) {
        action_failed(ManualTakeover::Action::Land);
        error = "下发飞控Land 失败: " + result_text(result);
        report_command_failed(error);
        return false;
    }
    SPDLOG_INFO("下发飞控指令成功: 降落（Land）");
    return true;
}

bool FlightControlModule::return_to_launch(std::string& error) {
    auto plugins = ensure_connected_plugins(error, "ReturnToLaunch");
    if (!plugins || !expect_action(ManualTakeover::Action::ReturnToLaunch, error)) {
        return false;
    }
    report_command_started("ReturnToLaunch");
    const auto result = await_action_result([action = plugins->action](mavsdk::Action::ResultCallback cb) {
        action->return_to_launch_async(std::move(cb));
    });
    if (result != mavsdk::Action::Result::Success) {
        action_failed(ManualTakeover::Action::ReturnToLaunch);
        error = "下发飞控ReturnToLaunch 失败: " + result_text(result);
        report_command_failed(error);
        return false;
    }
    SPDLOG_INFO("下发飞控指令成功: 返航（ReturnToLaunch）");
    return true;
}

bool FlightControlModule::send_hold_command(bool allow_when_canceled, std::string& error) {
    auto plugins = ensure_connected_plugins(error, "Hold");
    if (!plugins || !expect_action(ManualTakeover::Action::Hold, error)) {
        return false;
    }
    report_command_started("Hold");
    const auto result = await_action_result(
        [action = plugins->action](mavsdk::Action::ResultCallback cb) { action->hold_async(std::move(cb)); },
        allow_when_canceled);
    if (result != mavsdk::Action::Result::Success) {
        action_failed(ManualTakeover::Action::Hold);
        error = "下发飞控Hold 失败: " + result_text(result);
        report_command_failed(error);
        return false;
    }
    SPDLOG_INFO("下发飞控指令成功: 保持（Hold）");
    return true;
}

bool FlightControlModule::hold(std::string& error) {
    return send_hold_command(/*allow_when_canceled=*/false, error);
}

bool FlightControlModule::hold_on_cleanup(std::string& error) {
    return send_hold_command(/*allow_when_canceled=*/true, error);
}

bool FlightControlModule::stop_motor(std::string& error) {
    auto plugins = ensure_connected_plugins(error, "StopMotor", /*bypass_control_gate=*/true);
    if (!plugins) {
        return false;
    }
    report_command_started("StopMotor");
    const auto result = await_action_result(
        [action = plugins->action](mavsdk::Action::ResultCallback cb) { action->kill_async(std::move(cb)); },
        /*allow_when_canceled=*/false, /*bypass_takeover=*/true);
    if (result != mavsdk::Action::Result::Success) {
        error = "下发飞控StopMotor 失败: " + result_text(result);
        report_command_failed(error);
        return false;
    }
    SPDLOG_INFO("下发飞控指令成功: 停桨（StopMotor）");
    return true;
}

bool FlightControlModule::goto_waypoint(const plane::common::GeoPoint& point, std::string& error) {
    return upload_and_start_mission({point}, false, error);
}

bool FlightControlModule::execute_route(const std::vector<plane::common::GeoPoint>& points, std::string& error) {
    return upload_and_start_mission(points, true, error);
}

bool FlightControlModule::upload_and_start_mission(const std::vector<plane::common::GeoPoint>& points, bool fly_through,
                                                   std::string& error) {
    auto plugins = ensure_connected_plugins(error, "UploadMission");
    if (!plugins) {
        return false;
    }
    if (points.empty()) {
        error = "航点列表为空";
        report_command_failed("下发飞控UploadMission 失败: " + error);
        return false;
    }
    if (!std::isfinite(config_.fc_route_speed_m_s) || config_.fc_route_speed_m_s <= 0.0) {
        error = "航线速度配置非法";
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
        if (!std::isfinite(point.latitude) || !std::isfinite(point.longitude) || !std::isfinite(point.height) ||
            point.latitude < -90.0 || point.latitude > 90.0 || point.longitude < -180.0 || point.longitude > 180.0) {
            error = "航点经纬高非法";
            report_command_failed("下发飞控UploadMission 失败: " + error);
            return false;
        }
        mavsdk::Mission::MissionItem item;
        item.latitude_deg = point.latitude;
        item.longitude_deg = point.longitude;
        item.relative_altitude_m = point.height;
        item.speed_m_s = static_cast<float>(config_.fc_route_speed_m_s);
        item.is_fly_through = fly_through;
        plan.mission_items.push_back(item);
    }
    report_command_started("UploadMission（points.size=" + std::to_string(points.size()) + "）");
    const auto upload_result = await_mission_result(
        [mission = plugins->mission, plan = std::move(plan)](mavsdk::Mission::ResultCallback cb) mutable {
            mission->upload_mission_async(std::move(plan), std::move(cb));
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
    plugins = ensure_connected_plugins(error, "StartMission");
    if (!plugins || !expect_action(ManualTakeover::Action::Mission, error, static_cast<int>(points.size()))) {
        return false;
    }
    report_command_started("StartMission");
    const auto start_result = await_mission_result(
        [mission = plugins->mission](mavsdk::Mission::ResultCallback cb) { mission->start_mission_async(std::move(cb)); });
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

bool FlightControlModule::set_ned_velocity(const plane::common::NedVelocity& velocity, std::string& error) {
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

bool FlightControlModule::set_ned_velocity_acceleration(const plane::common::VelocityCommand& command,
                                                        double current_yaw_deg, std::string& error) {
    if (command.yaw.mode == plane::common::YawMode::Rate) {
        error = "Offboard 速度控制不支持角速度航向约束模式";
        report_offboard_error("Offboard 速度", error, true);
        return false;
    }
    const double yaw_deg =
        command.yaw.mode == plane::common::YawMode::Angle ? command.yaw.yaw_rad * (180.0 / kPi) : current_yaw_deg;
    const std::array vel_values{command.vn_m_s, command.ve_m_s, command.vd_m_s, yaw_deg};
    const bool vel_ok = std::all_of(vel_values.begin(), vel_values.end(), [](double value) {
        return std::isfinite(value) && std::abs(value) <= std::numeric_limits<float>::max();
    });
    const bool accel_ok = !command.accel_feedforward_m_s2 ||
                          std::all_of(command.accel_feedforward_m_s2->begin(), command.accel_feedforward_m_s2->end(),
                                      [](double value) {
                                          return std::isfinite(value) &&
                                                 std::abs(value) <= std::numeric_limits<float>::max();
                                      });
    if (!vel_ok || !accel_ok) {
        error = "Offboard 速度、加速度或航向超出有限浮点范围";
        report_offboard_error("Offboard 速度", error, true);
        return false;
    }
    const mavsdk::Offboard::VelocityNedYaw velocity{static_cast<float>(command.vn_m_s),
                                                   static_cast<float>(command.ve_m_s),
                                                   static_cast<float>(command.vd_m_s), static_cast<float>(yaw_deg)};
    std::optional<mavsdk::Offboard::AccelerationNed> acceleration;
    if (command.accel_feedforward_m_s2) {
        const auto& accel = *command.accel_feedforward_m_s2;
        acceleration = mavsdk::Offboard::AccelerationNed{static_cast<float>(accel[0]), static_cast<float>(accel[1]),
                                                         static_cast<float>(accel[2])};
    }
    return set_velocity_setpoint(velocity, acceleration, error);
}

bool FlightControlModule::start_offboard_and_commit(const OffboardHandle& handle, std::uint64_t gen,
                                                    const std::function<void()>& commit_setpoint_locked,
                                                    std::string& error) {
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        if (offboard_generation_ != gen || !connected_ || !control_can_advance() ||
            smooth_brake_aborted_.load(std::memory_order_acquire)) {
            error = "Offboard 启动前状态已失效";
            return false;
        }
        offboard_start_attempted_ = true;
        offboard_started_at_ = ManualTakeover::Clock::now();
    }
    report_command_started("OffboardStart");
    const auto start_result = await_offboard_result(
        [offboard = handle.offboard](mavsdk::Offboard::ResultCallback cb) { offboard->start_async(std::move(cb)); },
        kStartOffboardTimeout);
    if (start_result != mavsdk::Offboard::Result::Success) {
        error = "下发飞控 OffboardStart 失败: " + result_text(start_result);
        report_command_failed(error);
        return false;
    }

    bool committed = false;
    bool should_rollback_stop = false;
    const bool interrupted = is_takeover_or_canceled() || smooth_brake_aborted_.load(std::memory_order_acquire);
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        if (offboard_generation_ == gen && connected_ && control_can_advance() && !interrupted) {
            if (commit_setpoint_locked) {
                commit_setpoint_locked();
            }
            offboard_active_ = true;
            offboard_handover_ = false;
            committed = true;
        } else {
            // 仅在同一 Offboard 实例未交班、未激活且仍保有控制权（且非急停打断）时回滚停止。
            should_rollback_stop = !offboard_handover_ && !offboard_active_ && connected_ &&
                                   offboard_handle_.offboard == handle.offboard && control_can_advance() &&
                                   !smooth_brake_aborted_.load(std::memory_order_acquire);
        }
    }
    if (!committed) {
        if (should_rollback_stop) {
            std::string rollback_error;
            if (expect_action(ManualTakeover::Action::Hold, rollback_error)) {
                const auto stop_result = await_offboard_result(
                    [offboard = handle.offboard](mavsdk::Offboard::ResultCallback cb) {
                        offboard->stop_async(std::move(cb));
                    },
                    kStopOffboardTimeout, true);
                if (stop_result != mavsdk::Offboard::Result::Success) {
                    action_failed(ManualTakeover::Action::Hold);
                }
            }
        }
        error = "Offboard 启动期间状态已失效";
        return false;
    }
    if (!expect_action(ManualTakeover::Action::Offboard, error)) {
        return false;
    }
    return true;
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

    OffboardHandle handle;
    std::uint64_t gen = 0;
    bool already_active = false;
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        if (!offboard_handle_.offboard || !connected_) {
            error = "飞控未连接";
        } else {
            handle = offboard_handle_;
            gen = offboard_generation_;
            offboard_handover_ = false;
            already_active = offboard_active_;
            if (already_active) {
                velocity_setpoint_ = velocity;
                acceleration_setpoint_ = acceleration;
                offboard_setpoint_kind_ = OffboardSetpointKind::VelocityNed;
            }
        }
    }
    if (!handle.offboard) {
        report_offboard_error("Offboard 速度", "Offboard 速度设定值下发失败: " + error);
        return false;
    }
    diagnostics_.offboard_input_validity(connection_generation_.load(), "Offboard 速度", true);
    if (already_active) {
        return true;
    }

    const mavsdk::Offboard::Result result = send_velocity_setpoint_on(handle.offboard, velocity, acceleration);
    report_offboard_result("Offboard 速度", result);
    if (result != mavsdk::Offboard::Result::Success) {
        error = "Offboard 设定值下发失败: " + result_text(result);
        return false;
    }
    if (!start_offboard_and_commit(
            handle, gen,
            [&]() {
                velocity_setpoint_ = velocity;
                acceleration_setpoint_ = acceleration;
                offboard_setpoint_kind_ = OffboardSetpointKind::VelocityNed;
            },
            error)) {
        return false;
    }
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

    OffboardHandle handle;
    std::uint64_t gen = 0;
    bool already_active = false;
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        if (!offboard_handle_.offboard || !connected_) {
            error = "飞控未连接";
        } else {
            handle = offboard_handle_;
            gen = offboard_generation_;
            already_active = offboard_active_;
            attitude_setpoint_ = setpoint;
            offboard_setpoint_kind_ = OffboardSetpointKind::Attitude;
            offboard_handover_ = false;
        }
    }
    if (!handle.offboard) {
        report_offboard_error("Offboard Attitude", "Offboard Attitude 设定值下发失败: " + error);
        return false;
    }
    diagnostics_.offboard_input_validity(connection_generation_.load(), "Offboard Attitude", true);

    const mavsdk::Offboard::Result result = handle.offboard->set_attitude(setpoint);
    report_offboard_result("Offboard Attitude", result);
    if (result != mavsdk::Offboard::Result::Success) {
        error = "Offboard Attitude 设定值下发失败: " + result_text(result);
        return false;
    }
    if (already_active) {
        return true;
    }

    if (!start_offboard_and_commit(handle, gen, {}, error)) {
        return false;
    }
    SPDLOG_INFO(
        "下发飞控指令成功: Offboard 姿态启动（roll_deg={:.2f} pitch_deg={:.2f} "
        "yaw_deg={:.2f} thrust_value={:.3f}）",
        normalize_log_zero(setpoint.roll_deg, 2), normalize_log_zero(setpoint.pitch_deg, 2),
        normalize_log_zero(setpoint.yaw_deg, 2), normalize_log_zero(setpoint.thrust_value, 3));
    return true;
}

bool FlightControlModule::set_body_rate_thrust(const BodyRateThrustSetpoint& command, std::string& error) {
    if (!wait_for_control(error)) {
        return false;
    }
    const double rad_to_deg = 180.0 / kPi;
    const std::array<double, 4> values{command.body_rate_frd_rad_s[0], command.body_rate_frd_rad_s[1],
                                       command.body_rate_frd_rad_s[2], command.thrust_normalized};
    if (!std::all_of(values.begin(), values.end(),
                     [](double value) { return std::isfinite(value) && std::abs(value) <= 1e6; }) ||
        command.thrust_normalized < 0.0 || command.thrust_normalized > 1.0) {
        error = "Offboard AttitudeRate 角速率或归一化推力非法";
        report_offboard_error("Offboard AttitudeRate", "Offboard AttitudeRate 设定值未能下发: " + error, true);
        return false;
    }

    mavsdk::Offboard::AttitudeRate setpoint{};
    setpoint.roll_deg_s = static_cast<float>(command.body_rate_frd_rad_s[0] * rad_to_deg);
    setpoint.pitch_deg_s = static_cast<float>(command.body_rate_frd_rad_s[1] * rad_to_deg);
    setpoint.yaw_deg_s = static_cast<float>(command.body_rate_frd_rad_s[2] * rad_to_deg);
    setpoint.thrust_value = static_cast<float>(command.thrust_normalized);

    OffboardHandle handle;
    std::uint64_t gen = 0;
    bool already_active = false;
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        if (!offboard_handle_.offboard || !connected_) {
            error = "飞控未连接";
        } else {
            handle = offboard_handle_;
            gen = offboard_generation_;
            already_active = offboard_active_;
            // 先切换种类再发送首帧角速率，防止 50ms 保活线程用旧速度/姿态设定值覆写交班首帧。
            offboard_setpoint_kind_ = OffboardSetpointKind::AttitudeRate;
            offboard_handover_ = false;
        }
    }
    if (!handle.offboard) {
        report_offboard_error("Offboard AttitudeRate", "Offboard AttitudeRate 设定值下发失败: " + error);
        return false;
    }
    diagnostics_.offboard_input_validity(connection_generation_.load(), "Offboard AttitudeRate", true);

    const mavsdk::Offboard::Result result = handle.offboard->set_attitude_rate(setpoint);
    report_offboard_result("Offboard AttitudeRate", result);
    if (result != mavsdk::Offboard::Result::Success) {
        error = "Offboard AttitudeRate 设定值下发失败: " + result_text(result);
        return false;
    }
    if (already_active) {
        return true;
    }

    // 首次切入 Offboard 前连续预发设定值，降低单帧丢包触发 PX4 NoSetpointSet 的风险。
    for (int frame = 1; frame < kBodyRatePrestartFrames; ++frame) {
        std::this_thread::sleep_for(kBodyRatePrestartInterval);
        if (!running_.load() || !connected_.load() || !control_can_advance() || is_takeover_or_canceled()) {
            error = "Offboard 角速率启动前状态已失效";
            return false;
        }
        const mavsdk::Offboard::Result pre_result = handle.offboard->set_attitude_rate(setpoint);
        report_offboard_result("Offboard AttitudeRate", pre_result);
        if (pre_result != mavsdk::Offboard::Result::Success) {
            error = "Offboard AttitudeRate 预发设定值失败: " + result_text(pre_result);
            return false;
        }
    }

    if (!start_offboard_and_commit(handle, gen, {}, error)) {
        return false;
    }
    SPDLOG_INFO(
        "下发飞控指令成功: Offboard 角速率启动（roll_deg_s={:.2f} pitch_deg_s={:.2f} "
        "yaw_deg_s={:.2f} thrust_value={:.3f}）",
        normalize_log_zero(setpoint.roll_deg_s, 2), normalize_log_zero(setpoint.pitch_deg_s, 2),
        normalize_log_zero(setpoint.yaw_deg_s, 2), normalize_log_zero(setpoint.thrust_value, 3));
    return true;
}

bool FlightControlModule::set_acceleration_ned(const plane::common::AccelerationCommand& command, std::string& error) {
    if (!wait_for_control(error)) {
        return false;
    }
    if (command.yaw.mode != plane::common::YawMode::None) {
        error = "Offboard AccelerationNed 暂不支持航向附加约束模式";
        report_offboard_error("Offboard AccelerationNed", "Offboard AccelerationNed 设定值未能下发: " + error, true);
        return false;
    }
    const std::array<double, 3> values{command.an_m_s2, command.ae_m_s2, command.ad_m_s2};
    if (!std::all_of(values.begin(), values.end(), [](double value) {
            return std::isfinite(value) && std::abs(value) <= std::numeric_limits<float>::max();
        })) {
        error = "Offboard AccelerationNed 加速度分量超出有限浮点范围";
        report_offboard_error("Offboard AccelerationNed", "Offboard AccelerationNed 设定值未能下发: " + error, true);
        return false;
    }

    mavsdk::Offboard::AccelerationNed setpoint{};
    setpoint.north_m_s2 = static_cast<float>(command.an_m_s2);
    setpoint.east_m_s2 = static_cast<float>(command.ae_m_s2);
    setpoint.down_m_s2 = static_cast<float>(command.ad_m_s2);

    OffboardHandle handle;
    std::uint64_t gen = 0;
    bool already_active = false;
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        if (!offboard_handle_.offboard || !connected_) {
            error = "飞控未连接";
        } else {
            handle = offboard_handle_;
            gen = offboard_generation_;
            already_active = offboard_active_;
            // 先切换种类再发送首帧加速度，防止 50ms 保活线程用旧速度/姿态设定值覆写交班首帧。
            offboard_setpoint_kind_ = OffboardSetpointKind::AccelerationNed;
            acceleration_setpoint_.reset();
            offboard_handover_ = false;
        }
    }
    if (!handle.offboard) {
        report_offboard_error("Offboard AccelerationNed", "Offboard AccelerationNed 设定值下发失败: " + error);
        return false;
    }
    diagnostics_.offboard_input_validity(connection_generation_.load(), "Offboard AccelerationNed", true);

    const mavsdk::Offboard::Result result = handle.offboard->set_acceleration_ned(setpoint);
    report_offboard_result("Offboard AccelerationNed", result);
    if (result != mavsdk::Offboard::Result::Success) {
        error = "Offboard AccelerationNed 设定值下发失败: " + result_text(result);
        return false;
    }
    if (already_active) {
        return true;
    }

    if (!start_offboard_and_commit(handle, gen, {}, error)) {
        return false;
    }
    SPDLOG_INFO(
        "下发飞控指令成功: Offboard 加速度启动（north_m_s2={:.2f} east_m_s2={:.2f} down_m_s2={:.2f}）",
        normalize_log_zero(setpoint.north_m_s2, 2), normalize_log_zero(setpoint.east_m_s2, 2),
        normalize_log_zero(setpoint.down_m_s2, 2));
    return true;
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
    auto plugins = current_plugins();
    if (!plugins || !plugins->passthrough) {
        error = "飞控未连接";
        return false;
    }
    {
        std::shared_lock<std::shared_mutex> lock(cache_mutex_);
        if (!connected_) {
            error = "飞控未连接";
            return false;
        }
        if (expected_link_generation && *expected_link_generation != link_generation_) {
            error = "飞控连接已变化，拒绝使用旧连接状态下发末制导 Start";
            return false;
        }
    }
    const auto& link = plugins->passthrough;
    const std::uint8_t target_system_id = link->get_target_sysid();
    const std::uint8_t target_component_id = link->get_target_compid();
    const auto result = link->queue_message(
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
    auto plugins = current_plugins();
    OffboardHandle replacement;
    if (connected_ && plugins && plugins->system) {
        replacement = OffboardHandle{plugins->mavsdk, plugins->system, std::make_shared<mavsdk::Offboard>(plugins->system)};
    }
    OffboardHandle old_handle;
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        offboard_setpoint_kind_ = OffboardSetpointKind::None;
        acceleration_setpoint_.reset();
        offboard_active_ = false;
        offboard_start_attempted_ = false;
        offboard_handover_ = true;
        ++offboard_generation_;
        // 析构 MAVSDK Offboard 插件只停止插件内部的设定值重发，不发送模式切换命令。
        old_handle = std::move(offboard_handle_);
        if (connected_ && replacement.offboard && old_handle.system == replacement.system) {
            offboard_handle_ = std::move(replacement);
        }
    }
    // 锁外按成员逆序析构旧实例与未安装的替补实例，避免在 offboard_mutex_ 内调用 MAVSDK。
    old_handle = {};
    replacement = {};
    SPDLOG_INFO("中制导设定值重发已停止，保持飞控当前 Offboard 模式等待末制导接管");
}

bool FlightControlModule::is_offboard_handed_over() const {
    std::lock_guard<std::mutex> lock(offboard_mutex_);
    return offboard_handover_;
}

RcSwitchState FlightControlModule::rc_smooth_takeover_switch_state() const {
    std::lock_guard<std::mutex> lock(rc_takeover_mutex_);
    return rc_smooth_takeover_.state();
}

void FlightControlModule::discard_offboard_state() {
    auto plugins = current_plugins();
    OffboardHandle replacement;
    if (connected_ && plugins && plugins->system) {
        replacement =
            OffboardHandle{plugins->mavsdk, plugins->system, std::make_shared<mavsdk::Offboard>(plugins->system)};
    }
    OffboardHandle old_handle;
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        offboard_handover_ = false;
        offboard_active_ = false;
        offboard_start_attempted_ = false;
        offboard_started_at_ = {};
        offboard_setpoint_kind_ = OffboardSetpointKind::None;
        acceleration_setpoint_.reset();
        ++offboard_generation_;
        old_handle = std::move(offboard_handle_);
        if (connected_ && replacement.offboard && old_handle.system == replacement.system) {
            offboard_handle_ = std::move(replacement);
        }
    }
    old_handle = {};
    replacement = {};
    diagnostics_.clear_offboard();
    SPDLOG_WARN("已仅清理机载本地 Offboard 状态，未向飞控下发模式切换指令");
}

void FlightControlModule::replace_offboard_handle_if_matching(const OffboardHandle& handle, bool during_stop) {
    auto plugins = current_plugins();
    OffboardHandle replacement;
    if (!during_stop && connected_ && plugins && plugins->system) {
        replacement =
            OffboardHandle{plugins->mavsdk, plugins->system, std::make_shared<mavsdk::Offboard>(plugins->system)};
    }
    OffboardHandle old_handle;
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        if (offboard_handle_.offboard == handle.offboard) {
            old_handle = std::move(offboard_handle_);
            if (!during_stop && connected_ && replacement.offboard && old_handle.system == replacement.system) {
                offboard_handle_ = std::move(replacement);
            }
        }
    }
    old_handle = {};
    replacement = {};
}

FlightControlModule::SmoothBrakeOutcome FlightControlModule::run_smooth_brake(
    const OffboardHandle& existing_handle, ManualTakeover::Clock::time_point offboard_started_at, std::string& error) {
    auto interrupted = [this]() {
        return !running_.load() || !connected_.load() || control_gate_.load() == ControlGate::Takeover ||
               smooth_brake_aborted_.load(std::memory_order_acquire);
    };
    if (interrupted()) {
        error = "缓减速启动前已触发接管、急停或中止";
        return SmoothBrakeOutcome::Interrupted;
    }

    SmoothBrakeConfig brake_cfg{};
    brake_cfg.enter_xy_speed_m_s = config_.fc_smooth_hover_enter_xy_speed_m_s;
    brake_cfg.enter_z_speed_m_s = config_.fc_smooth_hover_enter_z_speed_m_s;
    brake_cfg.enter_tilt_deg = config_.fc_smooth_hover_enter_tilt_deg;
    brake_cfg.exit_xy_speed_m_s = config_.fc_smooth_hover_exit_xy_speed_m_s;
    brake_cfg.exit_z_speed_m_s = config_.fc_smooth_hover_exit_z_speed_m_s;
    brake_cfg.exit_tilt_deg = config_.fc_smooth_hover_exit_tilt_deg;
    brake_cfg.settle_ms = config_.fc_smooth_hover_settle_ms;
    brake_cfg.decel_xy_m_s2 = config_.fc_smooth_hover_decel_xy_m_s2;
    brake_cfg.decel_descent_m_s2 = config_.fc_smooth_hover_decel_descent_m_s2;
    brake_cfg.decel_climb_m_s2 = config_.fc_smooth_hover_decel_climb_m_s2;
    brake_cfg.max_duration_ms = config_.fc_smooth_hover_max_duration_ms;

    SmoothBrakeController controller(brake_cfg);
    const OwnMotionState initial_motion = own_motion_state();
    if (!controller.needs_brake(initial_motion)) {
        return SmoothBrakeOutcome::NotNeeded;
    }

    OffboardHandle handle = existing_handle;
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        if (!handle.offboard) {
            handle = offboard_handle_;
        }
        offboard_setpoint_kind_ = OffboardSetpointKind::None;
        acceleration_setpoint_.reset();
    }
    if (!handle.offboard) {
        return SmoothBrakeOutcome::NotNeeded;
    }

    const auto now_start = SmoothBrakeController::Clock::now();
    controller.reset(initial_motion, now_start);
    const auto first_step = controller.step(initial_motion, 0.0, now_start);
    if (first_step.telemetry_invalid) {
        return SmoothBrakeOutcome::NotNeeded;
    }

    auto to_mavsdk_vel = [](const plane::common::NedVelocity& vel) {
        mavsdk::Offboard::VelocityNedYaw sp{};
        sp.north_m_s = static_cast<float>(vel.north_m_s);
        sp.east_m_s = static_cast<float>(vel.east_m_s);
        sp.down_m_s = static_cast<float>(vel.down_m_s);
        sp.yaw_deg = static_cast<float>(vel.yaw_deg);
        return sp;
    };

    SPDLOG_INFO(
        "启动高速受控缓减速: v_xy={:.2f} m/s vd={:.2f} m/s tilt={:.1f} deg decel_xy={:.1f} m/s^2 "
        "decel_descent={:.1f} m/s^2 decel_climb={:.1f} m/s^2 max_duration_ms={}",
        normalize_log_zero(first_step.measured_xy_speed_m_s, 2),
        normalize_log_zero(first_step.measured_z_speed_m_s, 2), normalize_log_zero(first_step.measured_tilt_deg, 1),
        normalize_log_zero(brake_cfg.decel_xy_m_s2, 1), normalize_log_zero(brake_cfg.decel_descent_m_s2, 1),
        normalize_log_zero(brake_cfg.decel_climb_m_s2, 1), brake_cfg.max_duration_ms);

    const auto step_period = std::chrono::milliseconds(kOffboardIntervalMs);
    auto last_tick = now_start;
    auto next_tick = now_start;
    int consecutive_send_failures = 0;

    while (true) {
        if (interrupted()) {
            const auto elapsed_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(SmoothBrakeController::Clock::now() - now_start)
                    .count();
            SPDLOG_WARN("高速受控缓减速被接管、急停或取消中断: elapsed_ms={}", elapsed_ms);
            error = "高速受控缓减速被中断";
            return SmoothBrakeOutcome::Interrupted;
        }

        {
            std::shared_lock<std::shared_mutex> lock(cache_mutex_);
            const bool mode_known = cache_.mode_updated != ManualTakeover::Clock::time_point{} &&
                                    cache_.flight_mode != mavsdk::Telemetry::FlightMode::Unknown &&
                                    (offboard_started_at == ManualTakeover::Clock::time_point{} ||
                                     cache_.mode_updated >= offboard_started_at);
            if (mode_known && cache_.flight_mode != mavsdk::Telemetry::FlightMode::Offboard) {
                SPDLOG_WARN("高速受控缓减速期间飞控已离开 Offboard 模式（flight_mode={}），停止缓减速",
                            magic_enum::enum_name(cache_.flight_mode));
                error = "飞控已离开 Offboard 模式";
                return SmoothBrakeOutcome::Interrupted;
            }
        }

        const auto now = SmoothBrakeController::Clock::now();
        const double dt_s = std::chrono::duration<double>(now - last_tick).count();
        last_tick = now;

        const OwnMotionState motion = own_motion_state();
        const auto step = controller.step(motion, dt_s, now);
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - now_start).count();
        if (step.telemetry_invalid) {
            SPDLOG_WARN("高速受控缓减速期间运动遥测失效，结束缓减速并转入 Hold: elapsed_ms={}", elapsed_ms);
            return SmoothBrakeOutcome::Completed;
        }
        if (step.settled) {
            SPDLOG_INFO(
                "高速受控缓减速达标，准备切入 Hold: elapsed_ms={} v_xy={:.2f} m/s vd={:.2f} m/s tilt={:.1f} deg",
                elapsed_ms, normalize_log_zero(step.measured_xy_speed_m_s, 2),
                normalize_log_zero(step.measured_z_speed_m_s, 2), normalize_log_zero(step.measured_tilt_deg, 1));
            return SmoothBrakeOutcome::Completed;
        }
        if (step.timed_out) {
            SPDLOG_WARN(
                "高速受控缓减速达到最大保护时长，强制切入 Hold: elapsed_ms={} v_xy={:.2f} m/s vd={:.2f} m/s "
                "tilt={:.1f} deg",
                elapsed_ms, normalize_log_zero(step.measured_xy_speed_m_s, 2),
                normalize_log_zero(step.measured_z_speed_m_s, 2), normalize_log_zero(step.measured_tilt_deg, 1));
            return SmoothBrakeOutcome::Completed;
        }

        const auto send_res = send_velocity_setpoint_on(handle.offboard, to_mavsdk_vel(step.setpoint), std::nullopt);
        report_offboard_result("Offboard 缓减速", send_res);
        if (send_res != mavsdk::Offboard::Result::Success) {
            if (++consecutive_send_failures >= 3) {
                SPDLOG_WARN("高速受控缓减速设定值连续下发失败，结束缓减速并切入 Hold: result={}",
                            result_text(send_res));
                return SmoothBrakeOutcome::Completed;
            }
        } else {
            consecutive_send_failures = 0;
        }

        next_tick += step_period;
        const auto after_send = SmoothBrakeController::Clock::now();
        if (next_tick < after_send) {
            next_tick = after_send + step_period;
        }
        std::unique_lock<std::mutex> lock(control_mutex_);
        control_cv_.wait_until(lock, next_tick, interrupted);
    }
}

void FlightControlModule::clear_offboard() { clear_offboard_impl(/*during_stop=*/false); }

void FlightControlModule::clear_offboard_impl(bool during_stop) {
    std::string error;
    if (!during_stop) {
        wait_for_control(error);
    }
    bool mode_known = false;
    mavsdk::Telemetry::FlightMode observed_mode = mavsdk::Telemetry::FlightMode::Unknown;
    ManualTakeover::Clock::time_point observed_mode_at{};
    {
        std::shared_lock<std::shared_mutex> lock(cache_mutex_);
        mode_known = cache_.mode_updated != ManualTakeover::Clock::time_point{} &&
                     cache_.flight_mode != mavsdk::Telemetry::FlightMode::Unknown;
        observed_mode = cache_.flight_mode;
        observed_mode_at = cache_.mode_updated;
    }
    bool handover_cleanup = false;
    bool was_active = false;
    bool was_start_attempted = false;
    ManualTakeover::Clock::time_point started_at{};
    OffboardHandle handle;
    {
        std::lock_guard<std::mutex> lock(offboard_mutex_);
        handover_cleanup = offboard_handover_;
        offboard_handover_ = false;
        offboard_setpoint_kind_ = OffboardSetpointKind::None;
        acceleration_setpoint_.reset();
        ++offboard_generation_;
        was_active = offboard_active_;
        was_start_attempted = offboard_start_attempted_;
        started_at = offboard_started_at_;
        offboard_active_ = false;
        offboard_start_attempted_ = false;
        offboard_started_at_ = {};
        handle = offboard_handle_;
    }
    const bool confirmed_not_offboard =
        mode_known && observed_mode != mavsdk::Telemetry::FlightMode::Offboard &&
        (started_at == ManualTakeover::Clock::time_point{} || observed_mode_at >= started_at);
    const bool stop_required = was_active || was_start_attempted || (handle.offboard && handle.offboard->is_active());
    diagnostics_.clear_offboard();
    if (handover_cleanup) {
        if (!during_stop) {
            if (confirmed_not_offboard) {
                SPDLOG_INFO("飞控当前不在 Offboard 模式（flight_mode={}），跳过末制导退出 Hold 下发",
                            magic_enum::enum_name(observed_mode));
            } else {
                std::string brake_error;
                const auto outcome = run_smooth_brake(handle, started_at, brake_error);
                if (outcome == SmoothBrakeOutcome::Interrupted) {
                    replace_offboard_handle_if_matching(handle, /*during_stop=*/false);
                    return;
                }
                static_cast<void>(send_hold_command(/*allow_when_canceled=*/true, error));
            }
        }
        return;
    }
    if (!stop_required || !handle.offboard) {
        return;
    }
    if (confirmed_not_offboard) {
        replace_offboard_handle_if_matching(handle, during_stop);
        SPDLOG_INFO("飞控当前不在 Offboard 模式（flight_mode={}），仅清理本地 Offboard 状态",
                    magic_enum::enum_name(observed_mode));
        return;
    }
    if (!during_stop) {
        std::string brake_error;
        const auto outcome = run_smooth_brake(handle, started_at, brake_error);
        if (outcome == SmoothBrakeOutcome::Interrupted) {
            replace_offboard_handle_if_matching(handle, /*during_stop=*/false);
            return;
        }
    }
    if (!expect_action(ManualTakeover::Action::Hold, error)) {
        // 析构只撤销 MAVSDK 内部定时发送及在途回调，保留飞手选定的飞行模式。
        replace_offboard_handle_if_matching(handle, during_stop);
        return;
    }
    report_command_started("OffboardStop");
    const auto stop_result = await_offboard_result(
        [offboard = handle.offboard](mavsdk::Offboard::ResultCallback cb) { offboard->stop_async(std::move(cb)); },
        during_stop ? kStopOffboardTimeout : kStartOffboardTimeout, true);
    if (stop_result != mavsdk::Offboard::Result::Success) {
        action_failed(ManualTakeover::Action::Hold);
        report_command_failed("下发飞控OffboardStop 失败: " + result_text(stop_result));
    } else {
        SPDLOG_INFO("下发飞控指令成功: Offboard 停止");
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

void FlightControlModule::publish_diagnostic(const std::optional<plane::common::Alert>& alert) const {
    if (alert) event_bus_.publish(events::kDiagnostic, *alert);
}

void FlightControlModule::report_command_started(const std::string& operation) const {
    if (!control_can_advance()) return;
    publish_diagnostic(plane::common::Alert{"flight_control_command_started", "开始下发飞控指令：" + operation});
}

void FlightControlModule::report_command_failed(const std::string& detail) const {
    // 接管后旧执行被发送门控正常阻止，不额外生成失败告警。
    if (control_gate_ == ControlGate::Takeover) return;
    report_error(detail);
    publish_diagnostic(plane::common::Alert{"flight_control_command_failed", detail});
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

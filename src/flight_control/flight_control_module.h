#pragma once

#include <mavsdk/mavsdk.h>
#include <mavsdk/plugins/action/action.h>
#include <mavsdk/plugins/mavlink_passthrough/mavlink_passthrough.h>
#include <mavsdk/plugins/mission/mission.h>
#include <mavsdk/plugins/offboard/offboard.h>
#include <mavsdk/plugins/param/param.h>
#include <mavsdk/plugins/telemetry/telemetry.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <string>
#include <thread>
#include <vector>

#include "core/config.h"
#include "core/event_bus.h"
#include "core/module.h"
#include "flight_control/async_wait.h"
#include "flight_control/chrony_time_sync.h"
#include "flight_control/flight_control_api.h"
#include "flight_control/flight_control_diagnostics.h"
#include "flight_control/flight_control_events.h"
#include "flight_control/manual_takeover.h"
#include "flight_control/rc_smooth_takeover.h"

namespace plane::flight_control {

/// 飞控接入：MAVSDK 连接管理、遥测聚合与能力分发（ARCHITECTURE §13）。
class FlightControlModule final : public plane::core::IModule, public FlightControlApi {
   public:
    FlightControlModule(plane::core::EventBus& event_bus, const plane::core::AppConfig& config);
    ~FlightControlModule() override;

    std::string name() const override;
    bool init() override;
    bool start() override;
    void stop() override;
    void release() override;

    void begin_control(std::uint64_t execution_id) override;
    void cancel_execution(std::uint64_t execution_id) override;
    void abort_smooth_brake() override;
    bool end_control(std::uint64_t execution_id, bool acknowledge_takeover = false) override;
    bool control_can_advance() const override;

    bool arm(std::string& error) override;
    bool disarm(std::string& error) override;
    SelfCheckArmResult self_check_arm(const FlightStatus& expected, const std::atomic<bool>* active,
                                     std::string& error) override;
    bool self_check_disarm(const FlightStatus& expected, const std::atomic<bool>* active, std::string& error) override;
    bool takeoff(float height_m, std::string& error) override;
    bool land(std::string& error) override;
    bool return_to_launch(std::string& error) override;
    bool hold(std::string& error) override;
    bool hold_on_cleanup(std::string& error) override;
    bool stop_motor(std::string& error) override;
    bool goto_waypoint(const plane::common::GeoPoint& point, std::string& error) override;
    bool execute_route(const std::vector<plane::common::GeoPoint>& points, std::string& error) override;
    bool set_ned_velocity(const plane::common::NedVelocity& velocity, std::string& error) override;
    bool set_ned_velocity_acceleration(const plane::common::VelocityCommand& command,
                                       double current_yaw_deg, std::string& error) override;
    bool set_attitude(const AttitudeSetpoint& setpoint, std::string& error) override;
    bool set_body_rate_thrust(const BodyRateThrustSetpoint& setpoint, std::string& error) override;
    bool set_acceleration_ned(const plane::common::AccelerationCommand& command, std::string& error) override;
    bool get_cached_flight_control_params(FlightControlParams& params, std::string& error) const override;
    std::optional<TerminalGuidanceStatus> terminal_guidance_status() const override;
    bool start_terminal_guidance(std::uint64_t expected_link_generation, std::string& error) override;
    bool stop_terminal_guidance(std::string& error) override;
    void release_offboard_setpoints() override;
    bool is_offboard_handed_over() const override;
    RcSwitchState rc_smooth_takeover_switch_state() const override;
    void discard_offboard_state() override;
    void clear_offboard() override;

    std::string link_state() const override;
    plane::flight_control::FlightStatus flight_status() const override;
    plane::common::VehicleState own_state() const override;
    OwnMotionState own_motion_state() const override;
    void set_motion_state_listener(std::function<void(const OwnMotionState&)> listener) override;

   private:
    struct TelemetryCache {
        double latitude_deg = 0.0;
        double longitude_deg = 0.0;
        float relative_altitude_m = 0.0F;
        float absolute_altitude_m = 0.0F;
        double home_latitude_deg = 0.0;
        double home_longitude_deg = 0.0;
        float home_relative_altitude_m = 0.0F;
        float home_absolute_altitude_m = 0.0F;
        float roll_deg = 0.0F;
        float pitch_deg = 0.0F;
        float yaw_deg = 0.0F;
        float roll_rate_rad_s = 0.0F;
        float pitch_rate_rad_s = 0.0F;
        float yaw_rate_rad_s = 0.0F;
        bool body_rate_valid = false;
        float vn_m_s = 0.0F;
        float ve_m_s = 0.0F;
        float vd_m_s = 0.0F;
        float airspeed_m_s = 0.0F;
        float voltage_v = 0.0F;
        mavsdk::Telemetry::FlightMode flight_mode = mavsdk::Telemetry::FlightMode::Unknown;
        bool armed = false;
        bool in_air = false;
        mavsdk::Telemetry::LandedState landed_state = mavsdk::Telemetry::LandedState::Unknown;
        int mission_current = 0;
        int mission_total = 0;
        float takeoff_altitude_m = 0.0F;
        ManualTakeover::Clock::time_point position_updated{};
        ManualTakeover::Clock::time_point motion_updated{};
        ManualTakeover::Clock::time_point mission_progress_updated{};
        ManualTakeover::Clock::time_point armed_updated{};
        ManualTakeover::Clock::time_point ground_updated{};
        ManualTakeover::Clock::time_point mode_updated{};
        std::string last_alert_status_text_type;
        std::string last_alert_status_text;
        std::int64_t last_alert_status_text_ms = 0;
    };

    struct SelfCheckAction {
        std::uint64_t link_generation;
        std::string flight_mode;
        bool arming;
        const std::atomic<bool>* active;
        bool allowed_send = false;
        std::string blocked_reason;
    };

    /// 飞控接入后的不可变插件快照；外部调用拷贝一份 shared_ptr 后在锁外调用 MAVSDK。
    struct PluginSet {
        std::shared_ptr<mavsdk::Mavsdk> mavsdk;
        std::shared_ptr<mavsdk::System> system;
        std::shared_ptr<mavsdk::Action> action;
        std::shared_ptr<mavsdk::Telemetry> telemetry;
        std::shared_ptr<mavsdk::Mission> mission;
        std::shared_ptr<mavsdk::Param> param;
        std::shared_ptr<mavsdk::MavlinkPassthrough> passthrough;
    };

    /// 绑定 Mavsdk/System/Offboard 生命周期，按成员逆序确保 Offboard 先于 Mavsdk 析构。
    struct OffboardHandle {
        std::shared_ptr<mavsdk::Mavsdk> mavsdk;
        std::shared_ptr<mavsdk::System> system;
        std::shared_ptr<mavsdk::Offboard> offboard;
    };

    std::string connection_url() const;
    void monitor_loop();
    void offboard_loop();
    void manual_takeover_loop();
    void rc_smooth_takeover_loop();
    void attach_system(const std::shared_ptr<mavsdk::System>& system);
    void detach_system();
    std::shared_ptr<const PluginSet> current_plugins() const;
    void reset_offboard_state();
    void clear_offboard_impl(bool during_stop);
    enum class SmoothBrakeOutcome { NotNeeded, Completed, Interrupted };
    SmoothBrakeOutcome run_smooth_brake(const OffboardHandle& existing_handle,
                                        ManualTakeover::Clock::time_point offboard_started_at, std::string& error);
    bool send_hold_command(bool allow_when_canceled, std::string& error);
    void replace_offboard_handle_if_matching(const OffboardHandle& handle, bool during_stop);
    void request_landed_state_stream_if_needed();
    void request_motion_telemetry_rates_if_needed();
    void request_current_mode_stream_if_needed();
    void request_rc_channels_stream_if_needed();
    void request_gps_time_sync_streams_if_needed();
    void suppress_raw_unused_streams_if_needed();
    bool gps_time_sync_active() const;
    void on_flight_mode_observed(std::uint64_t generation, mavsdk::Telemetry::FlightMode value,
                                 bool from_current_mode);
    void refresh_flight_control_params_cache_if_needed();
    void invalidate_flight_control_params_cache(const std::string& reason);
    plane::common::VehicleState build_own_state_locked() const;
    OwnMotionState build_own_motion_state_locked() const;
    void notify_motion_state(const OwnMotionState& motion) const;
    std::shared_ptr<const PluginSet> ensure_connected_plugins(std::string& error, const std::string& operation,
                                                              bool bypass_control_gate = false);
    FlightStatus flight_status_locked() const;
    std::optional<plane::common::Alert> update_link_state_locked(bool connected);
    bool allow_outgoing_message(const mavlink_message_t& message);
    std::string self_check_action_error_locked(const SelfCheckAction& action) const;
    SelfCheckArmResult run_self_check_action(const FlightStatus& expected, bool arming,
                                            const std::atomic<bool>* active, std::string& error);
    bool wait_for_control(std::string& error);
    bool expect_action(ManualTakeover::Action action, std::string& error, int mission_total = 0);
    void action_failed(ManualTakeover::Action action);
    void update_takeover_evidence();
    ManualTakeover::Evidence takeover_evidence_locked() const;
    bool apply_takeover_result_locked(const ManualTakeover::Result& result);
    bool is_takeover_or_canceled() const;
    bool upload_and_start_mission(const std::vector<plane::common::GeoPoint>& points, bool fly_through,
                                  std::string& error);
    bool set_velocity_setpoint(mavsdk::Offboard::VelocityNedYaw velocity,
                              std::optional<mavsdk::Offboard::AccelerationNed> acceleration, std::string& error);
    bool start_offboard_and_commit(const OffboardHandle& handle, std::uint64_t gen,
                                   const std::function<void()>& commit_setpoint_locked, std::string& error);
    mavsdk::Action::Result await_action_result(
        const std::function<void(mavsdk::Action::ResultCallback)>& register_callback,
        bool allow_when_canceled = false, bool bypass_takeover = false);
    mavsdk::Mission::Result await_mission_result(
        const std::function<void(mavsdk::Mission::ResultCallback)>& register_callback);
    mavsdk::Offboard::Result await_offboard_result(
        const std::function<void(mavsdk::Offboard::ResultCallback)>& register_callback,
        std::chrono::milliseconds timeout, bool allow_when_stopping = false);
    void publish_diagnostic(const std::optional<plane::common::Alert>& alert) const;
    void report_command_started(const std::string& operation) const;
    void report_command_failed(const std::string& detail) const;
    void report_offboard_error(const std::string& operation, const std::string& error, bool invalid_input = false);
    void report_offboard_result(const std::string& operation, mavsdk::Offboard::Result result);
    void report_error(const std::string& detail) const;
    bool send_terminal_guidance_command(std::uint8_t desired_state,
                                        std::optional<std::uint64_t> expected_link_generation, std::string& error);

    plane::core::EventBus& event_bus_;
    const plane::core::AppConfig& config_;
    FlightControlDiagnostics diagnostics_;
    AsyncWaitHub await_hub_;

    // 锁序：control_mutex_ -> cache_mutex_；其余互斥锁均为叶锁，禁止持任意锁调用 EventBus 或阻塞 MAVSDK。
    mutable std::shared_mutex cache_mutex_;
    TelemetryCache cache_;
    mavsdk::MavlinkPassthrough::MessageHandle terminal_guidance_message_handle_;
    mavsdk::MavlinkPassthrough::MessageHandle current_mode_message_handle_;
    mavsdk::MavlinkPassthrough::MessageHandle rc_channels_message_handle_;
    mavsdk::MavlinkPassthrough::MessageHandle gps_raw_int_message_handle_;
    mavsdk::MavlinkPassthrough::MessageHandle system_time_message_handle_;
    std::optional<TerminalGuidanceStatus> terminal_guidance_status_;
    std::chrono::steady_clock::time_point last_terminal_guidance_invalid_log_{};
    // link_generation_ 标记连通边沿代次（业务重连检测）；connection_generation_ 标记 System 挂载代次（回调生命周期）。
    std::uint64_t link_generation_ = 0;
    ManualTakeover::Clock::time_point last_landed_state_stream_request_{};
    ManualTakeover::Clock::time_point last_motion_rate_request_{};
    bool position_rate_configured_ = false;
    bool attitude_rate_configured_ = false;
    bool motion_rates_logged_ = false;
    bool telemetry_unused_rates_requested_ = false;
    std::size_t pending_telemetry_rate_requests_ = 0;
    bool current_mode_rate_requested_ = false;
    bool rc_channels_rate_requested_ = false;
    bool raw_unused_streams_suppressed_ = false;
    ManualTakeover::Clock::time_point last_gps_time_sync_rate_request_{};
    bool system_time_rate_configured_ = false;
    bool gps_raw_rate_configured_ = false;
    bool gps_time_sync_rates_logged_ = false;
    std::optional<SelfCheckAction> self_check_action_;
    std::atomic<bool> connected_{false};
    std::atomic<std::uint64_t> connection_generation_{0};

    mutable std::mutex control_mutex_;
    std::condition_variable control_cv_;
    ManualTakeover manual_takeover_;
    ManualTakeover::Clock::time_point last_current_mode_at_{};
    std::uint64_t execution_id_ = 0;
    std::atomic<std::uint64_t> active_execution_id_{0};
    std::atomic<std::uint64_t> canceled_execution_id_{0};
    std::atomic<bool> smooth_brake_aborted_{false};
    ManualTakeover::Clock::time_point mission_requested_at_{};
    int control_mission_total_ = 0;
    std::optional<ManualTakeoverEvent> takeover_event_;
    enum class ControlGate { Open, CheckingHold, Takeover };
    std::atomic<ControlGate> control_gate_{ControlGate::Open};

    mutable std::mutex flight_control_params_mutex_;
    FlightControlParams flight_control_params_cache_;
    bool flight_control_params_ready_ = false;
    std::uint64_t flight_control_params_link_generation_ = 0;
    std::string flight_control_params_error_ = "尚未连接飞控并读取 PX4 参数";
    std::int64_t last_flight_control_params_attempt_ms_ = 0;

    mutable std::mutex offboard_mutex_;
    enum class OffboardSetpointKind { None, VelocityNed, Attitude, AttitudeRate, AccelerationNed };
    mavsdk::Offboard::VelocityNedYaw velocity_setpoint_;
    std::optional<mavsdk::Offboard::AccelerationNed> acceleration_setpoint_;
    mavsdk::Offboard::Attitude attitude_setpoint_;
    OffboardSetpointKind offboard_setpoint_kind_ = OffboardSetpointKind::None;
    bool offboard_active_ = false;
    bool offboard_start_attempted_ = false;
    bool offboard_handover_ = false;
    ManualTakeover::Clock::time_point offboard_started_at_{};
    std::uint64_t offboard_generation_ = 0;

    mutable std::mutex rc_takeover_mutex_;
    std::condition_variable rc_takeover_cv_;
    RcSmoothTakeoverDetector rc_smooth_takeover_;
    std::optional<RcSmoothTakeoverEvent> rc_smooth_takeover_event_;

    mutable std::mutex time_sync_mutex_;
    GpsTimeSync gps_time_sync_;
    std::uint64_t time_sync_link_generation_ = 0;
    enum class TimeSyncRuntimeState { Idle, Syncing, Paused, WaitingGpsFix, SendError };
    TimeSyncRuntimeState time_sync_state_ = TimeSyncRuntimeState::Idle;
    GpsTimeSyncPauseReason last_time_sync_pause_reason_ = GpsTimeSyncPauseReason::None;
    bool time_sync_has_ever_sent_ = false;
    bool time_sync_saw_large_offset_ = false;
    bool time_sync_converged_logged_ = false;
    int time_sync_consecutive_sent_ = 0;
    std::uint64_t time_sync_sent_count_ = 0;
    std::chrono::steady_clock::time_point last_time_sync_heartbeat_at_{};
    std::chrono::steady_clock::time_point last_time_sync_wait_gps_log_at_{};
    std::chrono::steady_clock::time_point last_time_sync_utc_warn_at_{};
    std::chrono::steady_clock::time_point last_time_sync_jump_warn_at_{};
    std::chrono::steady_clock::time_point last_time_sync_send_warn_at_{};
    // 仅由 SYSTEM_TIME 回调在释放 time_sync_mutex_ 后单入口访问；stop() 回收 MAVSDK 后显式关闭 fd。
    ChronySockSender gps_time_sync_sender_;

    mutable std::mutex motion_listener_mutex_;
    std::function<void(const OwnMotionState&)> motion_state_listener_;

    mutable std::mutex plugin_set_mutex_;
    std::shared_ptr<mavsdk::Mavsdk> mavsdk_;
    std::shared_ptr<const PluginSet> plugins_;
    mavsdk::System::IsConnectedHandle is_connected_handle_{};
    OffboardHandle offboard_handle_;

    std::atomic<bool> running_{false};
    std::int64_t last_wait_log_ms_ = 0;
    std::thread monitor_thread_;
    std::thread offboard_thread_;
    std::thread manual_takeover_thread_;
    std::thread rc_smooth_takeover_thread_;
};

}  // namespace plane::flight_control

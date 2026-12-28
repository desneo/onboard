#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "algorithm/midcourse_alg.h"
#include "flight_control/rc_smooth_takeover.h"
#include "model/message.h"
#include "vehicle/control_command.h"

namespace plane::flight_control {

/// 飞控运行状态快照；模块内部使用 MAVSDK 枚举，对外只暴露基础字段。
struct FlightStatus {
    bool armed = false;
    bool in_air = false;
    int mission_current = 0;
    int mission_total = 0;
    float takeoff_altitude_m = 0.0F;  ///< 最近一次 Takeoff 指令高度
    bool connected = false;
    bool on_ground = false;
    bool landed_in_air = false;  ///< 飞控 landed_state 处于 InAir（区分 TakingOff 过渡态）
    std::chrono::steady_clock::time_point armed_updated{};
    std::chrono::steady_clock::time_point ground_updated{};
    std::chrono::steady_clock::time_point mode_updated{};
    std::string flight_mode;
    std::uint64_t link_generation = 0;
    bool mission_progress_received = false;      ///< 已收到航点进度回调
    std::string last_alert_status_text_type;     ///< 最近一条 Warning 及以上飞控 STATUSTEXT 原始级别
    std::string last_alert_status_text;          ///< 最近一条 Warning 及以上飞控 STATUSTEXT 原文
    std::int64_t last_alert_status_text_ms = 0;  ///< 最近一条告警级 STATUSTEXT 的本机单调接收时间（now_ms）
};

inline constexpr auto kSelfCheckTelemetryMaxAge = std::chrono::seconds(3);

inline bool self_check_telemetry_fresh(std::chrono::steady_clock::time_point updated,
                                       std::chrono::steady_clock::time_point now) {
    return updated != std::chrono::steady_clock::time_point{} && updated <= now &&
           now - updated <= kSelfCheckTelemetryMaxAge;
}

inline std::string self_check_ground_error(const FlightStatus& status, std::chrono::steady_clock::time_point now,
                                          bool require_fresh_mode = true) {
    if (!status.connected) return "飞控未连接";
    if (!self_check_telemetry_fresh(status.ground_updated, now) || !status.on_ground || status.in_air) {
        return "未确认飞机在地面";
    }
    if (require_fresh_mode && !self_check_telemetry_fresh(status.mode_updated, now)) return "飞行模式遥测未就绪";
    if (status.mode_updated != std::chrono::steady_clock::time_point{} &&
        status.flight_mode != "Posctl" && status.flight_mode != "Altctl" &&
        status.flight_mode != "Stabilized" && status.flight_mode != "Manual") {
        return "飞行模式不允许执行自检（flight_mode=" + status.flight_mode + "）";
    }
    return {};
}

enum class SelfCheckArmResult { Accepted, Rejected, Uncertain };

/// 飞控连接后缓存的 PX4 飞控系统参数；业务层不直接依赖 MAVSDK 参数类型。
struct FlightControlParams {
    double mpc_xy_vel_max = 0.0;
    double mpc_z_vel_max_up = 0.0;
    double mpc_z_vel_max_dn = 0.0;
    double mpc_acc_hor_max = 0.0;
};

/// 中制导 Attitude 输出；四元数为机体到 NED，推力为归一化标量 [0, 1]。
using AttitudeSetpoint = plane::common::AttitudeCommand;

/// 端到端 BodyRateThrust 输出；角速率为机体 FRD 三轴 [p, q, r]（rad/s），推力为归一化标量 [0, 1]。
struct BodyRateThrustSetpoint {
    std::array<double, 3> body_rate_frd_rad_s{0.0, 0.0, 0.0};
    double thrust_normalized = 0.0;
};

/// 飞控本机高频运动遥测快照（供端到端制导直接消费，不暴露 MAVSDK 类型）。
struct OwnMotionState {
    bool connected = false;
    bool in_air = false;
    bool position_valid = false;
    plane::common::GeoPoint geoPos{};
    double vn_m_s = 0.0;
    double ve_m_s = 0.0;
    double vd_m_s = 0.0;
    double roll_deg = 0.0;
    double pitch_deg = 0.0;
    double yaw_deg = 0.0;
    double roll_rate_rad_s = 0.0;
    double pitch_rate_rad_s = 0.0;
    double yaw_rate_rad_s = 0.0;
    bool body_rate_valid = false;
    double receive_time_s = 0.0;  ///< 最新飞控运动遥测的本机 CLOCK_MONOTONIC 单调接收时间戳（秒）；未收到有效运动遥测时为 0
};

enum class TerminalGuidanceState : std::uint8_t {
    NotStarted = 0,
    Striking = 1,
    Failed = 2,
};

struct TerminalGuidanceStatus {
    bool ready = false;
    std::uint8_t ready_msg = 0;
    TerminalGuidanceState state = TerminalGuidanceState::NotStarted;
    std::uint64_t link_generation = 0;
    std::chrono::steady_clock::time_point received_at{};
};

inline bool terminal_guidance_stop_confirmed(const std::optional<TerminalGuidanceStatus>& status,
                                             std::chrono::steady_clock::time_point stop_sent_at,
                                             bool initial_state_was_not_started = false,
                                             bool saw_non_not_started_after_stop = false) {
    return status && status->received_at >= stop_sent_at && status->state == TerminalGuidanceState::NotStarted &&
           (!initial_state_was_not_started || saw_non_not_started_after_stop);
}

inline bool terminal_guidance_status_belongs_to_link(const TerminalGuidanceStatus& status,
                                                     std::uint64_t link_generation) {
    return status.link_generation == link_generation;
}

/// Flight Control 对外稳定能力接口（ARCHITECTURE §13）。
class FlightControlApi {
   public:
    virtual ~FlightControlApi() = default;

    virtual void begin_control(std::uint64_t) {}
    /// 立即中断当前执行在途的异步飞控 RPC 等待，避免停树或接管清理等待阻塞。
    virtual void cancel_execution(std::uint64_t) {}
    /// 紧急指令（StopMotor/Disarm）无锁即时打断在途高速缓减速清理。
    virtual void abort_smooth_brake() {}
    /// 接管已触发时须由调度器确认清理完成，才能解除旧执行的飞控发送限制。
    virtual bool end_control(std::uint64_t, bool = false) { return true; }
    virtual bool control_can_advance() const { return true; }

    virtual bool arm(std::string& error) = 0;
    virtual bool disarm(std::string& error) = 0;
    virtual SelfCheckArmResult self_check_arm(const FlightStatus&, const std::atomic<bool>*, std::string& error) {
        error = "飞控不支持自检解锁";
        return SelfCheckArmResult::Rejected;
    }
    virtual bool self_check_disarm(const FlightStatus&, const std::atomic<bool>*, std::string& error) {
        error = "飞控不支持自检上锁";
        return false;
    }
    virtual bool takeoff(float height_m, std::string& error) = 0;
    virtual bool land(std::string& error) = 0;
    virtual bool return_to_launch(std::string& error) = 0;
    virtual bool hold(std::string& error) = 0;
    /// 退出清理期切入 Hold（豁免本执行的 cancel_execution 标记，仍受人工接管与急停打断约束）。
    virtual bool hold_on_cleanup(std::string& error) { return hold(error); }
    virtual bool stop_motor(std::string& error) = 0;
    virtual bool goto_waypoint(const plane::common::GeoPoint& point, std::string& error) = 0;
    virtual bool execute_route(const std::vector<plane::common::GeoPoint>& points, std::string& error) = 0;
    virtual bool set_ned_velocity(const plane::common::NedVelocity& velocity, std::string& error) = 0;
    virtual bool set_ned_velocity_acceleration(const plane::common::VelocityCommand& command,
                                               double current_yaw_deg, std::string& error) = 0;
    virtual bool set_attitude(const AttitudeSetpoint& setpoint, std::string& error) = 0;
    /// 直接向飞控下发机体 FRD 角速率与归一化推力（由调用方高频独占直发，后台 offboard_loop 不重复重发）。
    virtual bool set_body_rate_thrust(const BodyRateThrustSetpoint&, std::string& error) {
        error = "飞控不支持机体角速率推力控制";
        return false;
    }
    /// 直接向飞控下发 NED 惯性加速度（不含重力补偿，由调用方高频独占直发，后台 offboard_loop 不重复重发）。
    virtual bool set_acceleration_ned(const plane::common::AccelerationCommand&, std::string& error) {
        error = "飞控不支持 NED 加速度控制";
        return false;
    }
    /// 返回飞控连接建立后预先读取的 PX4 飞控系统参数；本调用不访问 PX4。
    virtual bool get_cached_flight_control_params(FlightControlParams& params, std::string& error) const = 0;
    virtual std::optional<TerminalGuidanceStatus> terminal_guidance_status() const { return std::nullopt; }
    virtual bool start_terminal_guidance(std::uint64_t, std::string& error) {
        error = "飞控不支持末制导启动";
        return false;
    }
    virtual bool stop_terminal_guidance(std::string&) { return false; }
    /// 停止机载 Offboard 设定值定时重发，但保持 PX4 当前飞行模式，供末制导接管。
    virtual void release_offboard_setpoints() {}
    /// 当前是否已向飞控末制导交班（用于退出清理识别交班临界点，禁止跳过 Stop 确认）。
    virtual bool is_offboard_handed_over() const { return false; }
    /// 读取遥控器平滑接管通道当前已确认的逻辑开关态。
    virtual RcSwitchState rc_smooth_takeover_switch_state() const { return RcSwitchState::Unknown; }
    /// 仅清理机载本地 Offboard 状态与句柄，不向飞控下发 Hold 或模式切换命令（用于末制导 Stop 确认超时保护）。
    virtual void discard_offboard_state() {}
    virtual void clear_offboard() = 0;
    virtual void clear_ned_velocity() { clear_offboard(); }

    virtual std::string link_state() const = 0;
    virtual plane::flight_control::FlightStatus flight_status() const = 0;
    /// 直接读取飞控模块维护的最新本机状态快照（零中间层拷贝）。
    virtual plane::common::VehicleState own_state() const { return {}; }
    /// 读取包含机体系 FRD 角速率与单调时间戳的高频运动状态快照。
    virtual OwnMotionState own_motion_state() const {
        const auto own = own_state();
        const auto status = flight_status();
        OwnMotionState motion;
        motion.connected = status.connected;
        motion.in_air = status.in_air;
        motion.position_valid = status.connected;
        motion.geoPos = own.geoPos;
        motion.vn_m_s = own.vn_m_s;
        motion.ve_m_s = own.ve_m_s;
        motion.vd_m_s = own.vd_m_s;
        motion.roll_deg = own.roll_deg;
        motion.pitch_deg = own.pitch_deg;
        motion.yaw_deg = own.yaw_deg;
        motion.receive_time_s =
            status.connected
                ? std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()
                : 0.0;
        return motion;
    }
    /// 注册或注销飞控运动遥测实时回调（传空函数注销）。
    virtual void set_motion_state_listener(std::function<void(const OwnMotionState&)>) {}
};

}  // namespace plane::flight_control

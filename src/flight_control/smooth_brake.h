#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>

#include "flight_control/flight_control_api.h"

namespace plane::flight_control {

/// 高速悬停受控缓减速参数（来源于 config/plane.ini [flight_control]）。
struct SmoothBrakeConfig {
    double enter_xy_speed_m_s = 8.0;
    double enter_z_speed_m_s = 2.5;
    double enter_tilt_deg = 18.0;
    double exit_xy_speed_m_s = 5.0;
    double exit_z_speed_m_s = 1.0;
    double exit_tilt_deg = 12.0;
    int settle_ms = 100;
    double decel_xy_m_s2 = 5.5;
    /// 下降/俯冲刹车最大减速度（vd > 0，向上加推力拉起兜底防拍地；对应 PX4 向上制动方向）。
    double decel_descent_m_s2 = 4.0;
    /// 爬升刹车最大减速度（vd < 0，向下温和收油门避免低油门失稳；对应 PX4 向下制动方向）。
    double decel_climb_m_s2 = 2.0;
    int max_duration_ms = 10000;
    /// 速度环领跑误差上限；<= 0 时自动按 clamp(decel * 0.75, 1.5, 5.0) 计算，避免高减速度被隐式限死或低减速度拉深油门。
    double velocity_lead_cap_m_s = 0.0;
};

/// 高速→低速受控缓减速纯算法控制器：
/// 以当前实测速度为起点，按受限水平/垂向减速度与速度环领跑误差上限生成 NED 速度斜坡，
/// 保证姿态平滑改平、稳高减速且不反向推油门加速，待连续达标或保护超时后允许切入 Hold。
class SmoothBrakeController {
   public:
    using Clock = std::chrono::steady_clock;

    struct StepResult {
        plane::common::NedVelocity setpoint{};
        double measured_xy_speed_m_s = 0.0;
        double measured_z_speed_m_s = 0.0;
        double measured_tilt_deg = 0.0;
        bool settled = false;
        bool timed_out = false;
        bool telemetry_invalid = false;
    };

    explicit SmoothBrakeController(const SmoothBrakeConfig& config) : config_(config) {}

    static bool has_valid_motion(const OwnMotionState& motion) {
        return motion.connected && motion.in_air && motion.receive_time_s > 0.0 && std::isfinite(motion.vn_m_s) &&
               std::isfinite(motion.ve_m_s) && std::isfinite(motion.vd_m_s) && std::isfinite(motion.roll_deg) &&
               std::isfinite(motion.pitch_deg) && std::isfinite(motion.yaw_deg);
    }

    bool needs_brake(const OwnMotionState& motion) const {
        if (!has_valid_motion(motion)) {
            return false;
        }
        const double xy_speed = std::hypot(motion.vn_m_s, motion.ve_m_s);
        const double z_speed = std::abs(motion.vd_m_s);
        const double tilt_deg = std::max(std::abs(motion.roll_deg), std::abs(motion.pitch_deg));
        return xy_speed > config_.enter_xy_speed_m_s || z_speed > config_.enter_z_speed_m_s ||
               tilt_deg > config_.enter_tilt_deg;
    }

    void reset(const OwnMotionState& motion, Clock::time_point now) {
        started_at_ = now;
        settled_since_.reset();
        hold_yaw_deg_ = std::isfinite(motion.yaw_deg) ? motion.yaw_deg : 0.0;
        cmd_xy_speed_ = std::isfinite(motion.vn_m_s) && std::isfinite(motion.ve_m_s)
                            ? std::hypot(motion.vn_m_s, motion.ve_m_s)
                            : 0.0;
        cmd_vz_ = std::isfinite(motion.vd_m_s) ? motion.vd_m_s : 0.0;
        if (cmd_xy_speed_ >= kMinDirectionSpeedMS) {
            last_dir_n_ = motion.vn_m_s / cmd_xy_speed_;
            last_dir_e_ = motion.ve_m_s / cmd_xy_speed_;
        } else {
            last_dir_n_ = 0.0;
            last_dir_e_ = 0.0;
        }
    }

    StepResult step(const OwnMotionState& motion, double dt_s, Clock::time_point now) {
        StepResult result{};
        if (!has_valid_motion(motion)) {
            result.telemetry_invalid = true;
            return result;
        }

        const double xy_speed = std::hypot(motion.vn_m_s, motion.ve_m_s);
        const double abs_vz = std::abs(motion.vd_m_s);
        const double tilt_deg = std::max(std::abs(motion.roll_deg), std::abs(motion.pitch_deg));
        result.measured_xy_speed_m_s = xy_speed;
        result.measured_z_speed_m_s = motion.vd_m_s;
        result.measured_tilt_deg = tilt_deg;

        const bool within_exit = xy_speed <= config_.exit_xy_speed_m_s && abs_vz <= config_.exit_z_speed_m_s &&
                                 tilt_deg <= config_.exit_tilt_deg;
        if (within_exit) {
            if (!settled_since_) {
                settled_since_ = now;
            }
            const auto settled_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - *settled_since_).count();
            if (settled_ms >= config_.settle_ms) {
                result.settled = true;
            }
        } else {
            settled_since_.reset();
        }

        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - started_at_).count();
        if (elapsed_ms >= config_.max_duration_ms) {
            result.timed_out = true;
        }

        const double clamped_dt = std::clamp(dt_s, 0.0, kMaxStepDtS);
        const double xy_lead_cap = effective_lead_cap(config_.decel_xy_m_s2);
        const double descent_lead_cap = effective_lead_cap(config_.decel_descent_m_s2);
        const double climb_lead_cap = effective_lead_cap(config_.decel_climb_m_s2);

        // 水平速度双边钳位斜坡：风阻减速更快时不反推加速，顺风/大惯性时限制速度环误差不拉爆倾角。
        cmd_xy_speed_ = std::min(cmd_xy_speed_, xy_speed);
        cmd_xy_speed_ = std::max(0.0, cmd_xy_speed_ - config_.decel_xy_m_s2 * clamped_dt);
        cmd_xy_speed_ = std::max(cmd_xy_speed_, std::max(0.0, xy_speed - xy_lead_cap));
        if (xy_speed >= kMinDirectionSpeedMS) {
            last_dir_n_ = motion.vn_m_s / xy_speed;
            last_dir_e_ = motion.ve_m_s / xy_speed;
        } else {
            cmd_xy_speed_ = 0.0;
        }

        // 垂向速度非对称平滑收敛至 0 实现自动稳高：
        // 下降（vd > 0）按 decel_descent_m_s2 向上加推力兜底；爬升（vd < 0）按 decel_climb_m_s2 温和收油门保姿态。
        if (cmd_vz_ * motion.vd_m_s <= 0.0) {
            cmd_vz_ = 0.0;
        } else if (std::abs(motion.vd_m_s) < std::abs(cmd_vz_)) {
            cmd_vz_ = motion.vd_m_s;
        }
        if (cmd_vz_ > 0.0) {
            cmd_vz_ = std::max(0.0, cmd_vz_ - config_.decel_descent_m_s2 * clamped_dt);
        } else if (cmd_vz_ < 0.0) {
            cmd_vz_ = std::min(0.0, cmd_vz_ + config_.decel_climb_m_s2 * clamped_dt);
        }
        if (motion.vd_m_s > 0.0) {
            cmd_vz_ = std::max(cmd_vz_, std::max(0.0, motion.vd_m_s - descent_lead_cap));
        } else if (motion.vd_m_s < 0.0) {
            cmd_vz_ = std::min(cmd_vz_, std::min(0.0, motion.vd_m_s + climb_lead_cap));
        }
        if (abs_vz <= kZeroVerticalDeadbandMS) {
            cmd_vz_ = 0.0;
        }

        result.setpoint.north_m_s = cmd_xy_speed_ * last_dir_n_;
        result.setpoint.east_m_s = cmd_xy_speed_ * last_dir_e_;
        result.setpoint.down_m_s = cmd_vz_;
        result.setpoint.yaw_deg = hold_yaw_deg_;
        return result;
    }

   private:
    double effective_lead_cap(double decel_m_s2) const {
        if (config_.velocity_lead_cap_m_s > 0.0 && std::isfinite(config_.velocity_lead_cap_m_s)) {
            return config_.velocity_lead_cap_m_s;
        }
        return std::clamp(decel_m_s2 * kLeadCapPerDecelS, kMinLeadCapMS, kMaxLeadCapMS);
    }

    static constexpr double kMinDirectionSpeedMS = 0.3;
    static constexpr double kZeroVerticalDeadbandMS = 0.2;
    static constexpr double kMaxStepDtS = 0.2;
    static constexpr double kLeadCapPerDecelS = 0.75;
    static constexpr double kMinLeadCapMS = 1.5;
    static constexpr double kMaxLeadCapMS = 5.0;

    SmoothBrakeConfig config_;
    Clock::time_point started_at_{};
    std::optional<Clock::time_point> settled_since_;
    double hold_yaw_deg_ = 0.0;
    double cmd_xy_speed_ = 0.0;
    double cmd_vz_ = 0.0;
    double last_dir_n_ = 0.0;
    double last_dir_e_ = 0.0;
};

}  // namespace plane::flight_control

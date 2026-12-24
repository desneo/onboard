#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "flight_control/flight_control_api.h"
#include "model/message.h"

namespace plane::task {

/// 机载地理围栏配置（来源于 config/plane.ini [geofence]）。
struct GeofenceConfig {
    bool enabled = true;
    double max_height_m = 250.0;
};

/// 机载地理围栏纯策略状态机（零外部依赖，可独立单测）。
/// 当前实现相对起飞点高度（geoPos.height）上限限制，后续新增其他围栏类型时统一在此扩展：
/// 1. 启动前拦截当前高度或目标高度超过上限的受限任务与指令，但不阻断返回安全空域的控制；
/// 2. 运行期在超限瞬间中止受限任务/指令；
/// 3. 处于上限以上启动且目标全部位于上限以内的 Waypoint/Route 进入 ReturningBelow 放行下降，
///    回落至安全空域（max_height_m - 迟滞裕量）后自动切回 Strict 监控，防止被困在高空无法返回。
class Geofence {
   public:
    enum class RuntimePolicy {
        Exempt,          ///< 永不因地理围栏中止（Land/RTL/Hover/Arm/Disarm/StopMotor/SelfCheck 或围栏关闭）
        Strict,          ///< 任意时刻 geoPos.height > max_height_m 即触发中止
        ReturningBelow,  ///< 在超限高度启动且全部目标 <= max_height_m 的 Waypoint/Route：放行下降直至回落安全区
    };

    enum class EvalResult {
        Ok,
        ReenteredSafeZone,
        Breached,
    };

    explicit Geofence(const GeofenceConfig& config = {}) : config_(config) {}

    const GeofenceConfig& config() const { return config_; }
    RuntimePolicy policy() const { return policy_; }

    static bool has_valid_height(const plane::flight_control::OwnMotionState& motion) {
        return motion.connected && motion.position_valid && std::isfinite(motion.geoPos.height);
    }

    bool check_task_start(const plane::common::TaskInfo& task,
                          const plane::flight_control::FlightStatus& flight_status,
                          const plane::flight_control::OwnMotionState& motion, double safe_height_m,
                          std::string& reason) const {
        reason.clear();
        if (!config_.enabled || task.taskAction != plane::common::TaskAction::Start ||
            task.taskCode != plane::common::TaskCode::AntiUav) {
            return true;
        }
        if (has_valid_height(motion) && static_cast<double>(motion.geoPos.height) > config_.max_height_m) {
            reason = "当前相对高度 geoPos.height=" + format_height(motion.geoPos.height) +
                     " m 已超过地理围栏上限 geofence.max_height_m=" + format_height(config_.max_height_m) +
                     " m，请先降至围栏高度以下再启动反无任务";
            return false;
        }
        if (!flight_status.in_air && std::isfinite(safe_height_m) && safe_height_m > config_.max_height_m) {
            reason = "默认安全起飞高度 safeHeight_m=" + format_height(safe_height_m) +
                     " m 超过地理围栏上限 geofence.max_height_m=" + format_height(config_.max_height_m) + " m";
            return false;
        }
        return true;
    }

    bool check_command_start(const plane::common::Command& command,
                             const plane::flight_control::FlightStatus& flight_status,
                             const plane::flight_control::OwnMotionState& motion, double safe_height_m,
                             std::string& reason) const {
        reason.clear();
        if (!config_.enabled) {
            return true;
        }
        using plane::common::CommandType;
        switch (command.type) {
            case CommandType::Land:
            case CommandType::RTL:
            case CommandType::Hover:
            case CommandType::Arm:
            case CommandType::Disarm:
            case CommandType::StopMotor:
            case CommandType::SelfCheck:
                return true;
            case CommandType::Takeoff: {
                if (has_valid_height(motion) && static_cast<double>(motion.geoPos.height) > config_.max_height_m) {
                    reason = "当前相对高度 geoPos.height=" + format_height(motion.geoPos.height) +
                             " m 已超过地理围栏上限 geofence.max_height_m=" + format_height(config_.max_height_m) +
                             " m，不允许执行起飞指令";
                    return false;
                }
                const double effective_height_m =
                    (std::isfinite(command.takeoffHeight_m) && command.takeoffHeight_m > 0.0F)
                        ? static_cast<double>(command.takeoffHeight_m)
                        : safe_height_m;
                if (std::isfinite(effective_height_m) && effective_height_m > config_.max_height_m) {
                    reason = "起飞目标相对高度 " + format_height(effective_height_m) +
                             " m 超过地理围栏上限 geofence.max_height_m=" + format_height(config_.max_height_m) + " m";
                    return false;
                }
                return true;
            }
            case CommandType::Waypoint: {
                if (!command.waypoints.empty()) {
                    const double target_height_m = static_cast<double>(command.waypoints.front().height);
                    if (std::isfinite(target_height_m) && target_height_m > config_.max_height_m) {
                        reason = "单航点目标相对高度 " + format_height(target_height_m) +
                                 " m 超过地理围栏上限 geofence.max_height_m=" + format_height(config_.max_height_m) +
                                 " m";
                        return false;
                    }
                }
                return true;
            }
            case CommandType::Route: {
                for (std::size_t index = 0; index < command.waypoints.size(); ++index) {
                    const double wp_height_m = static_cast<double>(command.waypoints[index].height);
                    if (std::isfinite(wp_height_m) && wp_height_m > config_.max_height_m) {
                        reason = "航线第 " + std::to_string(index + 1) + " 个航点相对高度 " +
                                 format_height(wp_height_m) + " m 超过地理围栏上限 geofence.max_height_m=" +
                                 format_height(config_.max_height_m) + " m";
                        return false;
                    }
                }
                if (!flight_status.in_air && std::isfinite(safe_height_m) && safe_height_m > config_.max_height_m) {
                    reason = "航线前置起飞安全高度 safeHeight_m=" + format_height(safe_height_m) +
                             " m 超过地理围栏上限 geofence.max_height_m=" + format_height(config_.max_height_m) + " m";
                    return false;
                }
                return true;
            }
        }
        return true;
    }

    RuntimePolicy begin_task() {
        policy_ = config_.enabled ? RuntimePolicy::Strict : RuntimePolicy::Exempt;
        return policy_;
    }

    RuntimePolicy begin_command(plane::common::CommandType type, const plane::flight_control::OwnMotionState& motion) {
        if (!config_.enabled) {
            policy_ = RuntimePolicy::Exempt;
            return policy_;
        }
        using plane::common::CommandType;
        switch (type) {
            case CommandType::Takeoff:
                policy_ = RuntimePolicy::Strict;
                break;
            case CommandType::Waypoint:
            case CommandType::Route:
                if (has_valid_height(motion) && static_cast<double>(motion.geoPos.height) > config_.max_height_m) {
                    policy_ = RuntimePolicy::ReturningBelow;
                } else {
                    policy_ = RuntimePolicy::Strict;
                }
                break;
            case CommandType::Land:
            case CommandType::RTL:
            case CommandType::Hover:
            case CommandType::Arm:
            case CommandType::Disarm:
            case CommandType::StopMotor:
            case CommandType::SelfCheck:
                policy_ = RuntimePolicy::Exempt;
                break;
        }
        return policy_;
    }

    void reset() { policy_ = RuntimePolicy::Exempt; }

    EvalResult evaluate(const plane::flight_control::OwnMotionState& motion, std::string& detail) {
        detail.clear();
        if (!config_.enabled || policy_ == RuntimePolicy::Exempt || !has_valid_height(motion)) {
            return EvalResult::Ok;
        }
        const double height_m = static_cast<double>(motion.geoPos.height);
        if (policy_ == RuntimePolicy::ReturningBelow) {
            const double reentry_margin_m = std::min(kReturnReentryMarginM, config_.max_height_m * 0.1);
            const double reentry_height_m = std::max(0.0, config_.max_height_m - reentry_margin_m);
            if (height_m <= reentry_height_m) {
                policy_ = RuntimePolicy::Strict;
                return EvalResult::ReenteredSafeZone;
            }
            return EvalResult::Ok;
        }
        if (height_m > config_.max_height_m) {
            detail = "触发高度围栏限制：当前相对高度 geoPos.height=" + format_height(height_m) +
                     " m 超过上限 geofence.max_height_m=" + format_height(config_.max_height_m) +
                     " m，已中止自动控制";
            return EvalResult::Breached;
        }
        return EvalResult::Ok;
    }

   private:
    static constexpr double kReturnReentryMarginM = 2.0;

    static std::string format_height(double value) {
        if (!std::isfinite(value)) {
            return "NaN";
        }
        const double normalized = std::abs(value) < 0.05 ? 0.0 : value;
        char buffer[32];
        std::snprintf(buffer, sizeof(buffer), "%.1f", normalized);
        return std::string(buffer);
    }

    GeofenceConfig config_;
    RuntimePolicy policy_ = RuntimePolicy::Exempt;
};

}  // namespace plane::task

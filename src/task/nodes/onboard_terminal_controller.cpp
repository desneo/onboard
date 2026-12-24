#include "task/nodes/onboard_terminal_controller.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <magic_enum/magic_enum.hpp>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <variant>

#include "core/log_value.h"
#include "core/time_utils.h"

namespace plane::task {
namespace {

using Clock = std::chrono::steady_clock;

constexpr std::int64_t kSummaryLogIntervalMs = 1000;
constexpr auto kActivateWaitTimeout = std::chrono::milliseconds(500);
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

std::string trim(const std::string& text) {
    const auto begin = text.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos) {
        return {};
    }
    const auto end = text.find_last_not_of(" \t\r\n");
    return text.substr(begin, end - begin + 1);
}

std::string strip_inline_comment(const std::string& text) {
    for (std::size_t index = 0; index < text.size(); ++index) {
        if ((text[index] == '#' || text[index] == ';') &&
            (index == 0 || std::isspace(static_cast<unsigned char>(text[index - 1])))) {
            return text.substr(0, index);
        }
    }
    return text;
}

std::string to_lower(std::string text) {
    for (char& ch : text) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return text;
}

bool parse_ini_double(const std::string& text, double& out) {
    if (text.empty()) {
        return false;
    }
    errno = 0;
    const char* begin = text.c_str();
    char* end = nullptr;
    const double parsed = std::strtod(begin, &end);
    if (end == begin || *end != '\0' || errno == ERANGE || !std::isfinite(parsed)) {
        return false;
    }
    out = parsed;
    return true;
}

struct TerminalIniMetadata {
    plane::common::SeekerType seeker_type = plane::common::SeekerType::Strapdown;
    double gimbal_mount_pitch_deg = 0.0;
    double gimbal_mount_yaw_deg = 0.0;
};

/// 从末制导分档 INI 的 [terminal_algorithm] 节提取 seeker_type 与平台安装角，与 terminal_config.cpp 保持同口径。
/// 省略键时按库默认值（Strapdown、安装角 0°）处理。
bool read_terminal_ini_metadata(const std::string& ini_path, TerminalIniMetadata& out, std::string& error) {
    std::ifstream file(ini_path);
    if (!file.is_open()) {
        error = "无法打开机载末制导算法配置文件: path=" + ini_path;
        return false;
    }
    bool found_section = false;
    bool in_section = false;
    TerminalIniMetadata parsed{};
    std::string line;
    int line_no = 0;
    while (std::getline(file, line)) {
        ++line_no;
        if (line_no == 1 && line.size() >= 3 && static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB && static_cast<unsigned char>(line[2]) == 0xBF) {
            line.erase(0, 3);
        }
        line = trim(line);
        if (line.empty() || line.front() == '#' || line.front() == ';') {
            continue;
        }
        if (line.front() == '[') {
            const auto close = line.find(']');
            if (close == std::string::npos) {
                error = ini_path + ":" + std::to_string(line_no) + ": 配置节缺少 ']'";
                return false;
            }
            const std::string section = trim(line.substr(1, close - 1));
            in_section = (section == "terminal_algorithm");
            found_section = found_section || in_section;
            continue;
        }
        if (!in_section) {
            continue;
        }
        const auto eq = line.find('=');
        if (eq == std::string::npos) {
            continue;
        }
        const std::string key = trim(line.substr(0, eq));
        const std::string value = trim(strip_inline_comment(line.substr(eq + 1)));
        if (key == "seeker_type") {
            const std::string lower = to_lower(value);
            if (lower == "strapdown") {
                parsed.seeker_type = plane::common::SeekerType::Strapdown;
            } else if (lower == "two_axis_gimbal") {
                parsed.seeker_type = plane::common::SeekerType::TwoAxisGimbal;
            } else {
                error = ini_path + ":" + std::to_string(line_no) + ": 非法 seeker_type=" + lower;
                return false;
            }
        } else if (key == "gimbal_mount_pitch_deg") {
            if (!parse_ini_double(value, parsed.gimbal_mount_pitch_deg)) {
                error = ini_path + ":" + std::to_string(line_no) + ": 非法 gimbal_mount_pitch_deg=" + value;
                return false;
            }
        } else if (key == "gimbal_mount_yaw_deg") {
            if (!parse_ini_double(value, parsed.gimbal_mount_yaw_deg)) {
                error = ini_path + ":" + std::to_string(line_no) + ": 非法 gimbal_mount_yaw_deg=" + value;
                return false;
            }
        }
    }
    if (file.bad()) {
        error = "读取机载末制导算法配置文件失败: path=" + ini_path;
        return false;
    }
    if (!found_section) {
        error = ini_path + ": 缺少 [terminal_algorithm] 章节";
        return false;
    }
    out = parsed;
    return true;
}

bool is_supported_platform_pod_model(const std::string& pod_model) {
    return pod_model == "aisheng-d65" || pod_model == "aisheng-d75";
}

std::array<double, 3> quat_rotate(const std::array<double, 4>& q, const std::array<double, 3>& v) {
    const double tx = 2.0 * (q[2] * v[2] - q[3] * v[1]);
    const double ty = 2.0 * (q[3] * v[0] - q[1] * v[2]);
    const double tz = 2.0 * (q[1] * v[1] - q[2] * v[0]);
    return {v[0] + q[0] * tx + (q[2] * tz - q[3] * ty),
            v[1] + q[0] * ty + (q[3] * tx - q[1] * tz),
            v[2] + q[0] * tz + (q[1] * ty - q[2] * tx)};
}

/// 将艾晟 D65/D75 报文的 NED 惯性球坐标视线角变化率 (los_yaw_rate_rad_s, los_pitch_rate_rad_s)
/// 还原为三维惯性 LOS 角速率向量 ω_ned，并逆旋转到与 PlatformSeeker::solve 同源的框架系分量。
std::array<double, 3> ned_spherical_los_rate_to_frame(double az_rad, double el_rad, double mount_pitch_rad,
                                                      double mount_yaw_rad, const std::array<double, 4>& quat_b2n,
                                                      double los_yaw_rate_rad_s, double los_pitch_rate_rad_s) {
    const double ca = std::cos(az_rad);
    const double sa = std::sin(az_rad);
    const double ce = std::cos(el_rad);
    const double se = std::sin(el_rad);
    const std::array<double, 3> xf{ce * ca, ce * sa, -se};
    const std::array<double, 3> yf{-sa, ca, 0.0};
    const std::array<double, 3> zf{se * ca, se * sa, ce};

    const double cy = std::cos(mount_yaw_rad);
    const double sy = std::sin(mount_yaw_rad);
    const double cp = std::cos(mount_pitch_rad);
    const double sp = std::sin(mount_pitch_rad);
    const double mount[3][3] = {{cy * cp, -sy, cy * sp}, {sy * cp, cy, sy * sp}, {-sp, 0.0, cp}};

    const std::array<double, 3> los_body{
        mount[0][0] * xf[0] + mount[0][1] * xf[1] + mount[0][2] * xf[2],
        mount[1][0] * xf[0] + mount[1][1] * xf[1] + mount[1][2] * xf[2],
        mount[2][0] * xf[0] + mount[2][1] * xf[1] + mount[2][2] * xf[2],
    };
    const std::array<double, 3> rhat_ned = quat_rotate(quat_b2n, los_body);
    const double horiz = std::hypot(rhat_ned[0], rhat_ned[1]);
    if (!std::isfinite(horiz) || horiz < 1e-6) {
        return {0.0, 0.0, 0.0};
    }

    const double cos_psi = rhat_ned[0] / horiz;
    const double sin_psi = rhat_ned[1] / horiz;
    const double cos_theta = horiz;
    const double sin_theta = -rhat_ned[2];
    const std::array<double, 3> omega_ned{
        -los_pitch_rate_rad_s * sin_psi + los_yaw_rate_rad_s * cos_theta * sin_theta * cos_psi,
        los_pitch_rate_rad_s * cos_psi + los_yaw_rate_rad_s * cos_theta * sin_theta * sin_psi,
        los_yaw_rate_rad_s * cos_theta * cos_theta,
    };

    const std::array<double, 4> quat_n2b{quat_b2n[0], -quat_b2n[1], -quat_b2n[2], -quat_b2n[3]};
    const std::array<double, 3> omega_body = quat_rotate(quat_n2b, omega_ned);
    const std::array<double, 3> omega_mount{
        mount[0][0] * omega_body[0] + mount[1][0] * omega_body[1] + mount[2][0] * omega_body[2],
        mount[0][1] * omega_body[0] + mount[1][1] * omega_body[1] + mount[2][1] * omega_body[2],
        mount[0][2] * omega_body[0] + mount[1][2] * omega_body[1] + mount[2][2] * omega_body[2],
    };
    return {
        xf[0] * omega_mount[0] + xf[1] * omega_mount[1] + xf[2] * omega_mount[2],
        yf[0] * omega_mount[0] + yf[1] * omega_mount[1] + yf[2] * omega_mount[2],
        zf[0] * omega_mount[0] + zf[1] * omega_mount[1] + zf[2] * omega_mount[2],
    };
}

std::array<double, 4> euler_deg_to_quat_body_to_ned(double roll_deg, double pitch_deg, double yaw_deg) {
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

bool build_ego_state(const plane::flight_control::OwnMotionState& motion, plane::common::SeekerType seeker_type,
                     plane::common::EgoState& out, std::string& reason) {
    if (!motion.connected) {
        reason = "飞控未连接";
        return false;
    }
    if (!motion.position_valid || !std::isfinite(static_cast<double>(motion.geoPos.height)) ||
        !std::isfinite(motion.vn_m_s) || !std::isfinite(motion.ve_m_s) || !std::isfinite(motion.vd_m_s) ||
        !std::isfinite(motion.roll_deg) || !std::isfinite(motion.pitch_deg) || !std::isfinite(motion.yaw_deg)) {
        reason = "飞控位置、速度或姿态欧拉角遥测无效";
        return false;
    }
    const bool body_rate_ok = motion.body_rate_valid && std::isfinite(motion.roll_rate_rad_s) &&
                              std::isfinite(motion.pitch_rate_rad_s) && std::isfinite(motion.yaw_rate_rad_s);
    if (seeker_type == plane::common::SeekerType::Strapdown && !body_rate_ok) {
        reason = "飞控机体角速度 omega_body_rad_s 遥测未就绪或非法";
        return false;
    }
    out = plane::common::EgoState{};
    out.geo_pos = motion.geoPos;
    out.vn_m_s = motion.vn_m_s;
    out.ve_m_s = motion.ve_m_s;
    out.vd_m_s = motion.vd_m_s;
    out.yaw_rad = motion.yaw_deg * kDegToRad;
    out.quat_body_to_ned = euler_deg_to_quat_body_to_ned(motion.roll_deg, motion.pitch_deg, motion.yaw_deg);
    if (body_rate_ok) {
        out.omega_body_rad_s =
            std::array<double, 3>{motion.roll_rate_rad_s, motion.pitch_rate_rad_s, motion.yaw_rate_rad_s};
    }
    return true;
}

std::int64_t optical_timestamp_ms(const plane::camera::PodOpticalState& optical) {
    if (std::isfinite(optical.sample_monotonic_s) && optical.sample_monotonic_s > 0.0) {
        return static_cast<std::int64_t>(std::llround(optical.sample_monotonic_s * 1000.0));
    }
    return plane::core::now_ms();
}

}  // namespace

struct OnboardTerminalController::Impl {
    struct Session {
        plane::algorithm::TerminalAlgorithm algorithm;
        plane::common::SeekerType seeker_type = plane::common::SeekerType::Unknown;
        double gimbal_mount_pitch_rad = 0.0;
        double gimbal_mount_yaw_rad = 0.0;
        double update_dt_s = 0.02;
        std::chrono::microseconds control_period{20000};
        std::atomic<bool> standby_only{true};
        std::atomic<bool> reattack_fallback_armed{false};
        std::atomic<std::int64_t> strike_start_ms{0};
        std::uint32_t last_optical_sequence = 0;
        bool last_optical_connected = false;
        std::optional<plane::algorithm::TerminalStatus> last_logged_status;
        std::optional<std::int64_t> last_summary_log_ms;
        std::optional<std::int64_t> last_warn_log_ms;
        std::optional<std::int64_t> last_seeker_warn_ms;
    };

    Impl(const plane::core::AppConfig& config_value, plane::flight_control::FlightControlApi& flight_control_value,
         plane::camera::CameraControlApi& camera_control_value)
        : config(config_value), flight_control(flight_control_value), camera_control(camera_control_value) {}

    void notify_control_thread(bool immediate = false) {
        {
            std::lock_guard<std::mutex> lock(wakeup_mutex);
            if (immediate) {
                wake_immediate = true;
            }
        }
        wakeup_cv.notify_all();
    }

    void update_cached_status(const plane::algorithm::TerminalStatus& status) {
        std::lock_guard<std::mutex> lock(status_mutex);
        cached_status = status;
    }

    plane::algorithm::TerminalStatus read_cached_status() const {
        std::lock_guard<std::mutex> lock(status_mutex);
        return cached_status;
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

    /// 迎头打击可重攻失败时，先复位算法并切回 Offboard 速度保活，避免线程退出与二次中制导衔接期间掉出 Offboard。
    void finish_retryable_strike_failure(Session& s, const plane::flight_control::OwnMotionState& motion,
                                         std::string reason) {
        stop_algorithm_safely(s);
        if (!s.reattack_fallback_armed.load(std::memory_order_acquire)) {
            flight_control.clear_offboard();
            record_failure(std::move(reason), /*retryable=*/false);
            return;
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
            SPDLOG_ERROR("机载末制导迎头失败切回 Offboard 速度保活失败，取消二次尾追并切 Hold: error={}", fc_error);
            flight_control.clear_offboard();
            record_failure(reason + "（Offboard 速度保活切换失败: " + fc_error + "）", /*retryable=*/false);
            return;
        }
        record_failure(std::move(reason), /*retryable=*/true);
    }

    void sleep_until_next_tick(Clock::time_point& next_tick, std::chrono::microseconds period) {
        next_tick += period;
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

    bool feed_optical_if_updated(Session& s, const plane::camera::PodOpticalState& optical,
                                 const plane::common::EgoState& ego, std::string& alg_error) {
        const bool new_frame = optical.frame_sequence > 0 && optical.frame_sequence != s.last_optical_sequence;
        const bool link_changed = optical.connected != s.last_optical_connected;
        if (!new_frame && !link_changed) {
            return true;
        }
        bool ok = false;
        if (s.seeker_type == plane::common::SeekerType::Strapdown) {
            plane::algorithm::StrapdownSeekerFrame frame{};
            const bool eps_finite = std::isfinite(optical.yaw_misalignment_deg) &&
                                    std::isfinite(optical.pitch_misalignment_deg);
            frame.valid = optical.connected && optical.tracking_valid && eps_finite;
            frame.locked = frame.valid;
            if (frame.valid) {
                frame.eps_img_rad = {optical.yaw_misalignment_deg * kDegToRad,
                                     optical.pitch_misalignment_deg * kDegToRad};
            }
            frame.timestamp_ms = optical_timestamp_ms(optical);
            ok = s.algorithm.updateStrapdownSeeker(frame, ego, alg_error);
        } else {
            plane::algorithm::PlatformSeekerFrame frame{};
            const bool gimbal_ok = optical.connected && optical.gimbal &&
                                   std::isfinite(optical.gimbal->yaw_deg) &&
                                   std::isfinite(optical.gimbal->pitch_deg) &&
                                   optical.gimbal->los_yaw_rate_deg_s &&
                                   optical.gimbal->los_pitch_rate_deg_s &&
                                   std::isfinite(*optical.gimbal->los_yaw_rate_deg_s) &&
                                   std::isfinite(*optical.gimbal->los_pitch_rate_deg_s) &&
                                   ego.quat_body_to_ned.has_value();
            frame.valid = gimbal_ok;
            frame.locked = gimbal_ok && optical.tracking_valid;
            if (gimbal_ok) {
                const double az = optical.gimbal->yaw_deg * kDegToRad;
                const double el = optical.gimbal->pitch_deg * kDegToRad;
                const double los_yaw_rate = *optical.gimbal->los_yaw_rate_deg_s * kDegToRad;
                const double los_pitch_rate = *optical.gimbal->los_pitch_rate_deg_s * kDegToRad;
                frame.frame_angle_rad = {az, el};
                frame.frame_rate_rad_s = {0.0, 0.0};
                frame.los_rate_rad_s = ned_spherical_los_rate_to_frame(
                    az, el, s.gimbal_mount_pitch_rad, s.gimbal_mount_yaw_rad, *ego.quat_body_to_ned, los_yaw_rate,
                    los_pitch_rate);
            }
            frame.timestamp_ms = optical_timestamp_ms(optical);
            ok = s.algorithm.updatePlatformSeeker(frame, ego, alg_error);
        }
        if (new_frame) {
            s.last_optical_sequence = optical.frame_sequence;
        }
        s.last_optical_connected = optical.connected;
        return ok;
    }

    void log_status_change(Session& s, const plane::algorithm::TerminalStatus& status) {
        if (!s.last_logged_status || s.last_logged_status->state != status.state ||
            s.last_logged_status->ready != status.ready || s.last_logged_status->fail != status.fail) {
            s.last_logged_status = status;
            SPDLOG_INFO("机载末制导算法状态变化: state={} ready={} fail={}", magic_enum::enum_name(status.state),
                        status.ready, magic_enum::enum_name(status.fail));
        }
    }

    void stop_algorithm_safely(Session& s) {
        std::string stop_error;
        static_cast<void>(s.algorithm.setDesiredState(plane::algorithm::TerminalDesiredState::Stop, stop_error));
    }

    bool dispatch_acceleration_output(const plane::algorithm::TerminalCommandOut& out, std::string& fail_reason) {
        if (out.command.mode != plane::common::ControlMode::Acceleration) {
            fail_reason = "机载末制导输出模式非法: mode=" + std::string(magic_enum::enum_name(out.command.mode));
            return false;
        }
        const auto* accel = std::get_if<plane::common::AccelerationCommand>(&out.command.value);
        if (accel == nullptr) {
            fail_reason = "机载末制导输出缺少 AccelerationCommand 载荷";
            return false;
        }
        std::string fc_error;
        if (!flight_control.set_acceleration_ned(*accel, fc_error)) {
            fail_reason = "机载末制导下发飞控加速度失败: " + fc_error;
            return false;
        }
        return true;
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
        while (!stop_requested.load(std::memory_order_acquire)) {
            const std::int64_t now_ms = plane::core::now_ms();

            // 原子消费 Standby -> Striking 交班激活请求（位于 control_can_advance 检查之前，避免交班阻塞）。
            bool perform_activation = false;
            {
                std::lock_guard<std::mutex> lock(state_mutex);
                if (activate_requested && s->standby_only.load(std::memory_order_acquire)) {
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
                    sleep_until_next_tick(next_tick, s->control_period);
                    continue;
                }
                const auto motion = flight_control.own_motion_state();
                plane::common::EgoState ego{};
                std::string ego_reason;
                if (!build_ego_state(motion, s->seeker_type, ego, ego_reason)) {
                    SPDLOG_ERROR("机载末制导激活失败: {}", ego_reason);
                    stop_algorithm_safely(*s);
                    flight_control.clear_offboard();
                    record_failure("机载末制导激活失败: " + ego_reason);
                    return;
                }
                const auto optical = camera_control.optical_state();
                std::string seeker_error;
                if (!feed_optical_if_updated(*s, optical, ego, seeker_error)) {
                    SPDLOG_ERROR("机载末制导激活拍量测更新失败: error={}", seeker_error);
                    stop_algorithm_safely(*s);
                    flight_control.clear_offboard();
                    record_failure("机载末制导激活拍量测更新失败: " + seeker_error);
                    return;
                }
                if (!optical.connected || !optical.tracking_valid) {
                    SPDLOG_ERROR("机载末制导激活瞬间导引头未处于有效跟踪状态，中止交班: connected={} tracking_valid={}",
                                 optical.connected, optical.tracking_valid);
                    finish_retryable_strike_failure(*s, motion, "机载末制导激活瞬间导引头失锁");
                    return;
                }
                std::string alg_error;
                const bool start_ok =
                    s->algorithm.setDesiredState(plane::algorithm::TerminalDesiredState::Start, alg_error);
                if (!start_ok) {
                    SPDLOG_ERROR("机载末制导 setDesiredState(Start) 失败: error={}", alg_error);
                    stop_algorithm_safely(*s);
                    flight_control.clear_offboard();
                    record_failure("机载末制导 setDesiredState(Start) 失败: " + alg_error);
                    return;
                }
                plane::algorithm::TerminalCommandOut out{};
                const bool update_ok = s->algorithm.update(ego, out, alg_error);
                update_cached_status(out.status);
                log_status_change(*s, out.status);
                if (!update_ok || out.status.state != plane::algorithm::TerminalState::Striking) {
                    const std::string reason =
                        !update_ok
                            ? ("机载末制导激活首拍 update 失败: " + alg_error)
                            : fmt::format("机载末制导激活未能进入 Striking: state={} ready={} fail={}",
                                          magic_enum::enum_name(out.status.state), out.status.ready,
                                          magic_enum::enum_name(out.status.fail));
                    SPDLOG_ERROR("{}", reason);
                    const bool retryable_activation_failure =
                        update_ok && out.status.fail != plane::algorithm::TerminalFailReason::InvalidInput;
                    if (retryable_activation_failure) {
                        finish_retryable_strike_failure(*s, motion, reason);
                    } else {
                        stop_algorithm_safely(*s);
                        flight_control.clear_offboard();
                        record_failure(reason);
                    }
                    return;
                }
                std::string dispatch_error;
                if (!dispatch_acceleration_output(out, dispatch_error)) {
                    if (!flight_control.control_can_advance()) {
                        {
                            std::lock_guard<std::mutex> lock(state_mutex);
                            activation_rejected = true;
                        }
                        state_cv.notify_all();
                        sleep_until_next_tick(next_tick, s->control_period);
                        continue;
                    }
                    SPDLOG_ERROR("{}", dispatch_error);
                    stop_algorithm_safely(*s);
                    flight_control.clear_offboard();
                    record_failure(dispatch_error);
                    return;
                }
                s->strike_start_ms.store(now_ms, std::memory_order_release);
                s->standby_only.store(false, std::memory_order_release);
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    activated = true;
                }
                state_cv.notify_all();
                SPDLOG_INFO("机载末制导已接管末端打击: seeker_type={} control_rate_hz={} timeout_ms={}",
                            magic_enum::enum_name(s->seeker_type), config.onboard_terminal_control_rate_hz,
                            config.onboard_terminal_timeout_ms);
                sleep_until_next_tick(next_tick, s->control_period);
                continue;
            }

            if (!flight_control.control_can_advance()) {
                sleep_until_next_tick(next_tick, s->control_period);
                continue;
            }

            const bool in_standby = s->standby_only.load(std::memory_order_acquire);
            if (!in_standby) {
                const std::int64_t elapsed_ms = now_ms - s->strike_start_ms.load(std::memory_order_acquire);
                if (elapsed_ms > config.onboard_terminal_timeout_ms) {
                    SPDLOG_ERROR("机载末制导运行超时，触发安全退出: elapsed_ms={} timeout_ms={}", elapsed_ms,
                                 config.onboard_terminal_timeout_ms);
                    const auto current_motion = flight_control.own_motion_state();
                    finish_retryable_strike_failure(
                        *s, current_motion,
                        fmt::format("机载末制导超时: timeout_ms={}", config.onboard_terminal_timeout_ms));
                    return;
                }
            }

            const auto motion = flight_control.own_motion_state();
            if (!motion.connected) {
                SPDLOG_ERROR("机载末制导{}期间飞控连接断开，停止控制", in_standby ? "后台监测" : "打击运行");
                stop_algorithm_safely(*s);
                if (!in_standby) {
                    flight_control.clear_offboard();
                }
                record_failure("机载末制导运行期间飞控连接断开");
                return;
            }

            plane::common::EgoState ego{};
            std::string ego_reason;
            if (!build_ego_state(motion, s->seeker_type, ego, ego_reason)) {
                if (!in_standby) {
                    SPDLOG_ERROR("机载末制导打击期间本机遥测异常: {}", ego_reason);
                    stop_algorithm_safely(*s);
                    flight_control.clear_offboard();
                    record_failure("机载末制导本机遥测异常: " + ego_reason);
                    return;
                }
                if (!s->last_warn_log_ms || now_ms - *s->last_warn_log_ms >= kSummaryLogIntervalMs) {
                    s->last_warn_log_ms = now_ms;
                    SPDLOG_WARN("机载末制导后台监测等待本机高频遥测就绪: {}", ego_reason);
                }
                sleep_until_next_tick(next_tick, s->control_period);
                continue;
            }

            const auto optical = camera_control.optical_state();
            std::string seeker_error;
            if (!feed_optical_if_updated(*s, optical, ego, seeker_error)) {
                if (!in_standby) {
                    SPDLOG_ERROR("机载末制导导引头量测更新失败: error={}", seeker_error);
                    stop_algorithm_safely(*s);
                    flight_control.clear_offboard();
                    record_failure("机载末制导导引头量测更新失败: " + seeker_error);
                    return;
                }
                if (!s->last_seeker_warn_ms || now_ms - *s->last_seeker_warn_ms >= kSummaryLogIntervalMs) {
                    s->last_seeker_warn_ms = now_ms;
                    SPDLOG_WARN("机载末制导后台监测导引头量测更新失败: error={}", seeker_error);
                }
            }

            plane::algorithm::TerminalCommandOut out{};
            std::string update_error;
            const bool update_ok = s->algorithm.update(ego, out, update_error);
            update_cached_status(out.status);
            log_status_change(*s, out.status);
            if (!update_ok) {
                SPDLOG_ERROR("机载末制导 TerminalAlgorithm::update 失败: standby={} error={}", in_standby,
                             update_error);
                stop_algorithm_safely(*s);
                if (!in_standby) {
                    flight_control.clear_offboard();
                }
                record_failure("机载末制导 update 失败: " + update_error);
                return;
            }

            if (!in_standby) {
                if (out.status.state == plane::algorithm::TerminalState::Failed) {
                    const std::string fail_name(magic_enum::enum_name(out.status.fail));
                    SPDLOG_ERROR("机载末制导算法进入 Failed 终态: fail={}", fail_name);
                    const bool retryable_fail =
                        out.status.fail == plane::algorithm::TerminalFailReason::TargetLost ||
                        out.status.fail == plane::algorithm::TerminalFailReason::SeekerTimeout;
                    if (retryable_fail) {
                        finish_retryable_strike_failure(*s, motion, "机载末制导打击失败: fail=" + fail_name);
                    } else {
                        stop_algorithm_safely(*s);
                        flight_control.clear_offboard();
                        record_failure("机载末制导打击失败: fail=" + fail_name);
                    }
                    return;
                }
                if (out.status.state != plane::algorithm::TerminalState::Striking) {
                    const std::string state_name(magic_enum::enum_name(out.status.state));
                    SPDLOG_ERROR("机载末制导运行期间状态异常退回: state={}", state_name);
                    stop_algorithm_safely(*s);
                    flight_control.clear_offboard();
                    record_failure("机载末制导运行期间状态异常退回: state=" + state_name);
                    return;
                }
                std::string dispatch_error;
                if (!dispatch_acceleration_output(out, dispatch_error)) {
                    if (!flight_control.control_can_advance()) {
                        sleep_until_next_tick(next_tick, s->control_period);
                        continue;
                    }
                    SPDLOG_ERROR("{}", dispatch_error);
                    stop_algorithm_safely(*s);
                    flight_control.clear_offboard();
                    record_failure(dispatch_error);
                    return;
                }
                if (!s->last_summary_log_ms || now_ms - *s->last_summary_log_ms >= kSummaryLogIntervalMs) {
                    s->last_summary_log_ms = now_ms;
                    const auto* accel = std::get_if<plane::common::AccelerationCommand>(&out.command.value);
                    SPDLOG_INFO(
                        "机载末制导运行状态: state=Striking an_m_s2={:.2f} ae_m_s2={:.2f} ad_m_s2={:.2f} "
                        "height_m={:.1f} tracking_valid={}",
                        plane::core::normalize_log_zero(accel ? accel->an_m_s2 : 0.0, 2),
                        plane::core::normalize_log_zero(accel ? accel->ae_m_s2 : 0.0, 2),
                        plane::core::normalize_log_zero(accel ? accel->ad_m_s2 : 0.0, 2),
                        plane::core::normalize_log_zero(static_cast<double>(ego.geo_pos.height), 1),
                        optical.tracking_valid);
                }
            }

            sleep_until_next_tick(next_tick, s->control_period);
        }
    }

    void stop_locked() {
        stop_requested.store(true, std::memory_order_release);
        notify_control_thread(/*immediate=*/true);
        if (control_thread.joinable()) {
            control_thread.join();
        }
        if (session) {
            stop_algorithm_safely(*session);
            session.reset();
        }
        update_cached_status(plane::algorithm::TerminalStatus{});
        {
            std::lock_guard<std::mutex> lock(state_mutex);
            activate_requested = false;
            activated = false;
            activation_rejected = false;
            loop_exited = false;
            failed = false;
            failure_retryable = false;
            failure_reason.clear();
        }
        stop_requested.store(false, std::memory_order_release);
    }

    const plane::core::AppConfig& config;
    plane::flight_control::FlightControlApi& flight_control;
    plane::camera::CameraControlApi& camera_control;

    std::mutex lifecycle_mutex;
    std::shared_ptr<Session> session;
    std::thread control_thread;

    std::atomic<bool> stop_requested{false};
    std::mutex wakeup_mutex;
    std::condition_variable wakeup_cv;
    bool wake_immediate = false;

    mutable std::mutex status_mutex;
    plane::algorithm::TerminalStatus cached_status{};

    std::mutex state_mutex;
    std::condition_variable state_cv;
    bool activate_requested = false;
    bool activated = false;
    bool activation_rejected = false;
    bool loop_exited = false;
    bool failed = false;
    bool failure_retryable = false;
    std::string failure_reason;
};

OnboardTerminalController::OnboardTerminalController(const plane::core::AppConfig& config,
                                                     plane::flight_control::FlightControlApi& flight_control,
                                                     plane::camera::CameraControlApi& camera_control)
    : impl_(std::make_unique<Impl>(config, flight_control, camera_control)) {}

OnboardTerminalController::~OnboardTerminalController() { stop(); }

bool OnboardTerminalController::begin_standby(std::string& error) {
    std::lock_guard<std::mutex> lifecycle_lock(impl_->lifecycle_mutex);
    impl_->stop_locked();

    const auto pod_seeker_type = plane::core::seeker_type_for_pod_model(impl_->config.pod_model);
    if (pod_seeker_type == plane::common::SeekerType::Unknown) {
        error = "无法根据 pod_model 启动机载末制导: pod_model=" +
                (impl_->config.pod_model.empty() ? std::string("<空>") : impl_->config.pod_model);
        return false;
    }
    if (impl_->config.onboard_terminal_config_file.empty()) {
        error = "缺少由 onboard_terminal.config_dir 与 pod_model 解析出的机载末制导算法配置文件路径";
        return false;
    }
    if (impl_->config.onboard_terminal_control_rate_hz <= 0 ||
        impl_->config.onboard_terminal_control_rate_hz > plane::core::kMaxOnboardTerminalControlRateHz) {
        error = "机载末制导配置非法: onboard_terminal.control_rate_hz 必须为 1 到 500 之间的正整数";
        return false;
    }
    if (impl_->config.onboard_terminal_timeout_ms <= 0) {
        error = "机载末制导配置非法: onboard_terminal.timeout_ms 必须为正整数";
        return false;
    }

    if (pod_seeker_type == plane::common::SeekerType::TwoAxisGimbal &&
        !is_supported_platform_pod_model(impl_->config.pod_model)) {
        error = "机载末制导两轴平台通道仅支持艾晟 D65/D75（含惯性视线角速度报文），不支持当前型号: pod_model=" +
                impl_->config.pod_model;
        return false;
    }

    TerminalIniMetadata ini_meta{};
    if (!read_terminal_ini_metadata(impl_->config.onboard_terminal_config_file, ini_meta, error)) {
        return false;
    }
    if (ini_meta.seeker_type != pod_seeker_type) {
        error = fmt::format("机载末制导配置文件 seeker_type 与本机 pod_model 不一致: ini_seeker_type={} pod_model={} "
                            "pod_seeker_type={}",
                            magic_enum::enum_name(ini_meta.seeker_type), impl_->config.pod_model,
                            magic_enum::enum_name(pod_seeker_type));
        return false;
    }

    auto s = std::make_shared<Impl::Session>();
    s->seeker_type = pod_seeker_type;
    s->gimbal_mount_pitch_rad = ini_meta.gimbal_mount_pitch_deg * kDegToRad;
    s->gimbal_mount_yaw_rad = ini_meta.gimbal_mount_yaw_deg * kDegToRad;
    s->update_dt_s = 1.0 / static_cast<double>(impl_->config.onboard_terminal_control_rate_hz);
    s->control_period = std::chrono::microseconds(
        std::max<std::int64_t>(1000, std::llround(1e6 / static_cast<double>(impl_->config.onboard_terminal_control_rate_hz))));

    SPDLOG_INFO("机载末制导算法 TerminalAlgorithm::initFromIni 输入: ini_path={} update_dt_s={:.4f} seeker_type={}",
                impl_->config.onboard_terminal_config_file, s->update_dt_s, magic_enum::enum_name(s->seeker_type));
    std::string init_error;
    const bool initialized = s->algorithm.initFromIni(impl_->config.onboard_terminal_config_file, s->update_dt_s, init_error);
    SPDLOG_INFO("机载末制导算法 TerminalAlgorithm::initFromIni 输出: 返回值={} error={}", initialized, init_error);
    if (!initialized) {
        error = "机载末制导 initFromIni 失败: " + init_error;
        return false;
    }

    impl_->session = s;
    impl_->update_cached_status(plane::algorithm::TerminalStatus{});
    impl_->control_thread = std::thread([impl = impl_.get(), s]() { impl->control_loop(s); });
    SPDLOG_INFO("机载末制导后台监测会话已启动: config_file={} control_rate_hz={} timeout_ms={} seeker_type={}",
                impl_->config.onboard_terminal_config_file, impl_->config.onboard_terminal_control_rate_hz,
                impl_->config.onboard_terminal_timeout_ms, magic_enum::enum_name(s->seeker_type));
    return true;
}

bool OnboardTerminalController::activate(std::string& error, bool reattack_fallback_armed, bool* retryable_out) {
    std::lock_guard<std::mutex> lifecycle_lock(impl_->lifecycle_mutex);
    if (retryable_out) {
        *retryable_out = false;
    }
    if (!impl_->session) {
        error = "机载末制导后台监测会话未启动";
        return false;
    }
    if (!impl_->session->standby_only.load(std::memory_order_acquire)) {
        std::lock_guard<std::mutex> lock(impl_->state_mutex);
        if (impl_->failed) {
            error = impl_->failure_reason.empty() ? "机载末制导已失败" : impl_->failure_reason;
            if (retryable_out) {
                *retryable_out = impl_->failure_retryable;
            }
            return false;
        }
        return true;
    }
    {
        std::lock_guard<std::mutex> lock(impl_->state_mutex);
        if (impl_->failed) {
            error = impl_->failure_reason.empty() ? "机载末制导后台监测异常" : impl_->failure_reason;
            if (retryable_out) {
                *retryable_out = impl_->failure_retryable;
            }
            return false;
        }
        impl_->session->reattack_fallback_armed.store(reattack_fallback_armed, std::memory_order_release);
        impl_->activate_requested = true;
        impl_->activated = false;
        impl_->activation_rejected = false;
    }
    impl_->notify_control_thread(/*immediate=*/true);

    bool ok = false;
    bool failed = false;
    bool retryable = false;
    bool rejected = false;
    {
        std::unique_lock<std::mutex> lock(impl_->state_mutex);
        const bool finished = impl_->state_cv.wait_for(lock, kActivateWaitTimeout, [this]() {
            return impl_->activated || impl_->activation_rejected || impl_->failed || impl_->loop_exited;
        });
        if (finished && impl_->activated && !impl_->failed) {
            ok = true;
        } else if (impl_->activation_rejected) {
            rejected = true;
            error = "当前执行因飞控模式切换已中止";
        } else if (impl_->failed) {
            failed = true;
            error = impl_->failure_reason.empty() ? "机载末制导激活失败" : impl_->failure_reason;
            retryable = impl_->failure_retryable;
        } else if (!finished) {
            error = "机载末制导激活等待超时";
        } else {
            error = "机载末制导控制线程已退出";
        }
    }
    if (retryable_out) {
        *retryable_out = retryable;
    }
    if (rejected) {
        return false;
    }
    if (!ok) {
        impl_->stop_locked();
        if (!failed && !retryable) {
            impl_->flight_control.clear_offboard();
        }
        return false;
    }
    return true;
}

plane::algorithm::TerminalStatus OnboardTerminalController::latest_status() const {
    if (!impl_) {
        return {};
    }
    return impl_->read_cached_status();
}

OnboardTerminalController::Status OnboardTerminalController::poll(std::string& error, bool* retryable_out) {
    std::lock_guard<std::mutex> lock(impl_->state_mutex);
    if (retryable_out) {
        *retryable_out = impl_->failed && impl_->failure_retryable;
    }
    if (impl_->failed) {
        error = impl_->failure_reason.empty() ? "机载末制导运行失败" : impl_->failure_reason;
        return Status::Failure;
    }
    if (impl_->loop_exited) {
        error = "机载末制导控制线程意外退出";
        return Status::Failure;
    }
    return Status::Running;
}

void OnboardTerminalController::stop() {
    if (!impl_) {
        return;
    }
    std::lock_guard<std::mutex> lifecycle_lock(impl_->lifecycle_mutex);
    impl_->stop_locked();
}

}  // namespace plane::task

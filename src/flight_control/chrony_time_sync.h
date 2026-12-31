#pragma once

#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>

namespace plane::flight_control {

/// Chrony refclock SOCK 协议魔数（"SOCK"）。
inline constexpr int kChronySockMagic = 0x534f434b;

/// Chrony refclock_sock.c 定义的标准 Unix Datagram 样本报文。
struct ChronySockSample {
    struct timeval tv{};  ///< 收到时间样本时的本地 CLOCK_REALTIME
    double offset = 0.0;  ///< 真实 UTC 减去本地系统时间（秒），正值表示本机偏慢
    int pulse = 0;        ///< 0 表示完整绝对时间戳样本（非纯 PPS 脉冲）
    int leap = 0;         ///< 0 表示无闰秒告警
    int _pad = 0;         ///< 填充保留字段
    int magic = kChronySockMagic;
};

static_assert(sizeof(ChronySockSample) == 40, "ChronySockSample 必须与 chrony refclock_sock.c 40 字节结构一致");
static_assert(std::is_trivially_copyable_v<ChronySockSample>, "ChronySockSample 必须为可平凡拷贝类型");
static_assert(offsetof(ChronySockSample, magic) == 36, "ChronySockSample.magic 偏移量必须为 36 字节");

/// 飞控 GPS 时间同步纯状态机配置。
struct GpsTimeSyncConfig {
    bool enabled = true;
    std::string sock_path = "/run/chrony/plane-gps.sock";
};

/// 飞控地面待命安全门控快照：仅在地面、已上锁、且无任何任务/控制指令执行时允许校时。
struct GpsTimeSyncGate {
    bool task_or_command_active = false;  ///< 当前存在活动任务或独立控制指令（active_execution_id != 0）
    bool armed_known = false;             ///< 飞控已上报有效解锁状态
    bool armed = false;                   ///< 飞控当前已解锁
    bool ground_known = false;            ///< 飞控已上报有效着地状态
    bool on_ground = false;               ///< 确认不在空中且着地状态为 OnGround

    bool allow_sync() const { return !task_or_command_active && armed_known && !armed && ground_known && on_ground; }
};

/// 暂停校时的细分原因，用于清晰日志追踪。
enum class GpsTimeSyncPauseReason {
    None,
    TaskOrCommandActive,
    Armed,
    NotOnGround,
    WaitingFlightTelemetry,
};

inline constexpr std::string_view gps_time_sync_pause_reason_text(GpsTimeSyncPauseReason reason) {
    switch (reason) {
        case GpsTimeSyncPauseReason::None:
            return "无";
        case GpsTimeSyncPauseReason::TaskOrCommandActive:
            return "任务或指令执行中";
        case GpsTimeSyncPauseReason::Armed:
            return "飞控已解锁";
        case GpsTimeSyncPauseReason::NotOnGround:
            return "飞机不在地面";
        case GpsTimeSyncPauseReason::WaitingFlightTelemetry:
            return "等待解锁或着地遥测就绪";
    }
    return "未知";
}

/// POSIX 非阻塞 AF_UNIX SOCK_DGRAM 发送器，由调用方在业务锁外使用。
class ChronySockSender {
   public:
    ChronySockSender() = default;
    ~ChronySockSender() { close_fd(); }

    ChronySockSender(const ChronySockSender&) = delete;
    ChronySockSender& operator=(const ChronySockSender&) = delete;

    bool send(const std::string& sock_path, const ChronySockSample& sample, int& err_no) {
        err_no = 0;
        if (sock_path.empty() || sock_path.size() >= sizeof(sockaddr_un::sun_path)) {
            err_no = EINVAL;
            return false;
        }
        if (fd_ < 0) {
            fd_ = ::socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
            if (fd_ < 0) {
                err_no = errno;
                return false;
            }
        }
        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        std::memcpy(addr.sun_path, sock_path.c_str(), sock_path.size() + 1);
        const auto sent = ::sendto(fd_, &sample, sizeof(sample), MSG_DONTWAIT | MSG_NOSIGNAL,
                                   reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
        if (sent == static_cast<ssize_t>(sizeof(sample))) {
            return true;
        }
        err_no = (sent < 0) ? errno : EMSGSIZE;
        // 仅在本地 fd 自身损坏时重置重建，避免 chronyd 重启期间频刷 socket 创建/销毁。
        if (err_no == EBADF) {
            fd_ = -1;
        } else if (err_no == ENOTSOCK || err_no == EPIPE || err_no == ECONNRESET) {
            close_fd();
        }
        return false;
    }

    void close_fd() {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

   private:
    int fd_ = -1;
};

/// 飞控 GPS 时间样本校验纯内存状态机（零 I/O、零回调）：
/// - 严格要求处于地面、已上锁且无活动任务/控制指令（GpsTimeSyncGate::allow_sync()）才产出样本；
/// - 要求 GPS_RAW_INT 处于 3D Fix（fix_type >= 3）且新鲜度在 3 s 内；
/// - 要求 SYSTEM_TIME.time_unix_usec 落在合法 UTC 区间（2024-01-01 ~ 2040-01-01）；
/// - 区分完全相同重复帧与严格回退/突跳/超断流窗：重复帧忽略，回退或跳变 > 200 ms 时以当前帧重设基线重新预热 3 帧，
///   彻底避免单帧未来脏包或 u-blox 闰秒回跳造成的永久锁死；
/// - 使用整数秒与微秒分别做差计算 offset_s，避免大浮点数相减舍入误差。
class GpsTimeSync {
   public:
    using Clock = std::chrono::steady_clock;

    // 2024-01-01T00:00:00Z 与 2040-01-01T00:00:00Z（微秒）
    static constexpr std::uint64_t kMinValidUtcUsec = 1704067200000000ULL;
    static constexpr std::uint64_t kMaxValidUtcUsec = 2208988800000000ULL;
    static constexpr std::uint8_t kMinGpsFixType = 3;
    static constexpr auto kGpsFixFreshness = std::chrono::seconds(3);
    static constexpr int kRequiredConsistentFrames = 3;
    static constexpr std::int64_t kMaxStepMismatchUsec = 200000;  // 200 ms
    static constexpr std::int64_t kMaxCheckGapUsec = 5000000;     // 5 s

    enum class Outcome {
        Disabled,
        PausedByTaskOrFlight,
        WaitingGpsFix,
        InvalidUtcRange,
        InvalidWallClock,
        Duplicate,
        ClockJumpReset,
        WarmingUp,
        ReadyToSend,
    };

    struct Decision {
        Outcome outcome = Outcome::Disabled;
        GpsTimeSyncPauseReason pause_reason = GpsTimeSyncPauseReason::None;
        double offset_ms = 0.0;
        std::uint8_t fix_type = 0;
        std::uint8_t satellites_visible = 0;
        std::uint64_t prev_unix_usec = 0;
        std::uint64_t curr_unix_usec = 0;
        double delta_unix_ms = 0.0;
        double delta_mono_ms = 0.0;
        std::optional<ChronySockSample> sample;
    };

    explicit GpsTimeSync(GpsTimeSyncConfig config = {}) : config_(std::move(config)) {}

    /// 记录 GPS_RAW_INT 定位状态；返回是否从有效 3D Fix 退化为无 3D Fix。
    bool observe_gps_fix(std::uint8_t fix_type, std::uint8_t satellites_visible, Clock::time_point mono_now) {
        if (!config_.enabled) {
            return false;
        }
        const bool was_valid = gps_fix_updated_ != Clock::time_point{} && gps_fix_type_ >= kMinGpsFixType;
        gps_fix_type_ = fix_type;
        gps_satellites_ = satellites_visible;
        gps_fix_updated_ = mono_now;
        if (fix_type < kMinGpsFixType) {
            reset_continuity();
            return was_valid;
        }
        return false;
    }

    Decision observe_system_time(std::uint64_t time_unix_usec, Clock::time_point mono_now, struct timeval wall_now,
                                 const GpsTimeSyncGate& gate) {
        Decision result{};
        result.curr_unix_usec = time_unix_usec;
        if (!config_.enabled) {
            result.outcome = Outcome::Disabled;
            return result;
        }

        if (wall_now.tv_usec < 0 || wall_now.tv_usec >= 1000000) {
            reset_continuity();
            result.outcome = Outcome::InvalidWallClock;
            return result;
        }

        const bool valid_utc = time_unix_usec >= kMinValidUtcUsec && time_unix_usec <= kMaxValidUtcUsec;
        double offset_s = 0.0;
        if (valid_utc) {
            const std::int64_t gps_sec = static_cast<std::int64_t>(time_unix_usec / 1000000ULL);
            const std::int64_t gps_usec = static_cast<std::int64_t>(time_unix_usec % 1000000ULL);
            offset_s = static_cast<double>(gps_sec - static_cast<std::int64_t>(wall_now.tv_sec)) +
                       static_cast<double>(gps_usec - static_cast<std::int64_t>(wall_now.tv_usec)) * 1e-6;
            result.offset_ms = offset_s * 1000.0;
        }

        const bool gps_fix_ok = gps_fix_updated_ != Clock::time_point{} && gps_fix_type_ >= kMinGpsFixType &&
                                (mono_now - gps_fix_updated_) <= kGpsFixFreshness;
        result.fix_type = gps_fix_type_;
        result.satellites_visible = gps_satellites_;

        // 1. 最高优先级安全门控：一旦进入任务/控制指令、飞控解锁、不在地面或遥测未就绪，立即停止投递。
        const GpsTimeSyncPauseReason pause_reason = classify_pause_reason(gate);
        if (pause_reason != GpsTimeSyncPauseReason::None) {
            reset_continuity();
            result.outcome = Outcome::PausedByTaskOrFlight;
            result.pause_reason = pause_reason;
            return result;
        }

        // 2. GPS 3D Fix 门控
        if (!gps_fix_ok) {
            reset_continuity();
            result.outcome = Outcome::WaitingGpsFix;
            return result;
        }

        // 3. UTC 合法区间门控
        if (!valid_utc) {
            reset_continuity();
            result.outcome = Outcome::InvalidUtcRange;
            return result;
        }

        // 4. 单调性与帧间一致性门控（严格区分同值重复帧 vs 回退/跳变/超窗重设基线，永不死锁）
        if (has_last_unix_) {
            const std::int64_t delta_mono_us =
                std::chrono::duration_cast<std::chrono::microseconds>(mono_now - last_mono_).count();
            if (time_unix_usec == last_unix_usec_ && delta_mono_us >= 0 && delta_mono_us <= kMaxCheckGapUsec) {
                result.outcome = Outcome::Duplicate;
                return result;
            }
            const std::int64_t delta_unix_us =
                time_unix_usec >= last_unix_usec_
                    ? static_cast<std::int64_t>(time_unix_usec - last_unix_usec_)
                    : -static_cast<std::int64_t>(last_unix_usec_ - time_unix_usec);
            const bool backward = time_unix_usec < last_unix_usec_;
            const bool bad_gap = delta_mono_us <= 0 || delta_mono_us > kMaxCheckGapUsec;
            const bool step_jump = !backward && !bad_gap &&
                                   std::llabs(delta_unix_us - delta_mono_us) > kMaxStepMismatchUsec;
            if (backward || bad_gap || step_jump) {
                result.prev_unix_usec = last_unix_usec_;
                result.delta_unix_ms = static_cast<double>(delta_unix_us) * 1e-3;
                result.delta_mono_ms = static_cast<double>(delta_mono_us) * 1e-3;
                last_unix_usec_ = time_unix_usec;
                last_mono_ = mono_now;
                consistent_frames_ = 1;
                result.outcome = Outcome::ClockJumpReset;
                return result;
            }
            if (consistent_frames_ < kRequiredConsistentFrames) {
                ++consistent_frames_;
            }
        } else {
            consistent_frames_ = 1;
        }

        has_last_unix_ = true;
        last_unix_usec_ = time_unix_usec;
        last_mono_ = mono_now;

        if (consistent_frames_ < kRequiredConsistentFrames) {
            result.outcome = Outcome::WarmingUp;
            return result;
        }

        ChronySockSample sample{};
        sample.tv = wall_now;
        sample.offset = offset_s;
        sample.pulse = 0;
        sample.leap = 0;
        sample._pad = 0;
        sample.magic = kChronySockMagic;
        result.sample = sample;
        result.outcome = Outcome::ReadyToSend;
        return result;
    }

    void reset_link() {
        gps_fix_type_ = 0;
        gps_satellites_ = 0;
        gps_fix_updated_ = {};
        reset_continuity();
    }

    const GpsTimeSyncConfig& config() const { return config_; }

   private:
    static GpsTimeSyncPauseReason classify_pause_reason(const GpsTimeSyncGate& gate) {
        if (gate.task_or_command_active) {
            return GpsTimeSyncPauseReason::TaskOrCommandActive;
        }
        if (!gate.armed_known || !gate.ground_known) {
            return GpsTimeSyncPauseReason::WaitingFlightTelemetry;
        }
        if (gate.armed) {
            return GpsTimeSyncPauseReason::Armed;
        }
        if (!gate.on_ground) {
            return GpsTimeSyncPauseReason::NotOnGround;
        }
        return GpsTimeSyncPauseReason::None;
    }

    void reset_continuity() {
        has_last_unix_ = false;
        last_unix_usec_ = 0;
        last_mono_ = {};
        consistent_frames_ = 0;
    }

    GpsTimeSyncConfig config_;
    std::uint8_t gps_fix_type_ = 0;
    std::uint8_t gps_satellites_ = 0;
    Clock::time_point gps_fix_updated_{};

    bool has_last_unix_ = false;
    std::uint64_t last_unix_usec_ = 0;
    Clock::time_point last_mono_{};
    int consistent_frames_ = 0;
};

}  // namespace plane::flight_control

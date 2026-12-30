#include "camera/pod_driver.h"

#include "camera/pod_frame_forwarder.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <spdlog/spdlog.h>
#include <unordered_set>
#include <utility>
#include <vector>

namespace plane::camera {
namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using plane::common::PodCommand;
using plane::common::PodCommandType;

constexpr auto kTelemetryTimeout = 1s;
constexpr int kMaxFramesPerTick = 64;
constexpr long kStandardImageWidth = 1920;
constexpr long kStandardImageHeight = 1080;

struct PixelPoint {
    long x;
    long y;
};

bool is_non_motion_command(PodCommandType type) {
    return type == PodCommandType::LockClickTarget || type == PodCommandType::AutoLockTarget ||
           type == PodCommandType::UnlockTarget ||
           type == PodCommandType::EnableDetection || type == PodCommandType::DisableDetection ||
           type == PodCommandType::EnableElectricLock || type == PodCommandType::DisableElectricLock ||
           type == PodCommandType::SwitchToWideLens || type == PodCommandType::SwitchToTeleLens;
}

bool valid_normalized_point(double x, double y) {
    return std::isfinite(x) && std::isfinite(y) && x >= 0.0 && x <= 1.0 && y >= 0.0 && y <= 1.0;
}

PixelPoint normalized_to_top_left_px(double x, double y) {
    return {std::clamp(std::lround(x * (kStandardImageWidth - 1)), 0L, kStandardImageWidth - 1),
            std::clamp(std::lround(y * (kStandardImageHeight - 1)), 0L, kStandardImageHeight - 1)};
}

std::uint8_t checksum(const PodFrame& frame, std::size_t offset) {
    unsigned sum = 0;
    for (; offset + 1 < frame.size(); ++offset) {
        sum += frame[offset];
    }
    return static_cast<std::uint8_t>(sum);
}

std::uint16_t read_u16(const PodFrame& frame, std::size_t offset) {
    return static_cast<std::uint16_t>(frame[offset] | (frame[offset + 1] << 8));
}

int read_i16(const PodFrame& frame, std::size_t offset) {
    const int value = read_u16(frame, offset);
    return value >= 0x8000 ? value - 0x10000 : value;
}

std::uint32_t read_u32(const PodFrame& frame, std::size_t offset) {
    return static_cast<std::uint32_t>(read_u16(frame, offset)) |
           (static_cast<std::uint32_t>(read_u16(frame, offset + 2)) << 16);
}

void write_u16(PodFrame& frame, std::size_t offset, std::uint16_t value) {
    frame[offset] = static_cast<std::uint8_t>(value);
    frame[offset + 1] = static_cast<std::uint8_t>(value >> 8);
}

void write_u32(PodFrame& frame, std::size_t offset, std::uint32_t value) {
    write_u16(frame, offset, static_cast<std::uint16_t>(value));
    write_u16(frame, offset + 2, static_cast<std::uint16_t>(value >> 16));
}

void populate_gimbal_fields(double yaw, double pitch, double yaw_rate, double pitch_rate,
                            std::map<std::string, plane::common::PodStateField>& fields) {
    fields.emplace("俯仰角（°）", pitch);
    fields.emplace("偏航角（°）", yaw);
    fields.emplace("俯仰角速度（°/s）", pitch_rate);
    fields.emplace("偏航角速度（°/s）", yaw_rate);
}

namespace aisheng_frame {

constexpr std::uint8_t kElectricLockOn = 0xE9;
constexpr std::uint8_t kElectricLockOff = 0x9E;
constexpr std::uint8_t kPointLock = 0xB7;
constexpr std::uint8_t kAutoLock = 0x5F;
constexpr std::uint8_t kAutoLockOff = 0xF5;
constexpr std::uint8_t kCancelLock = 0x8E;
constexpr std::uint8_t kDetectionOn = 0x3F;
constexpr std::uint8_t kDetectionOff = 0xF3;
constexpr std::uint8_t kDetectorSwitch = 0x53;
constexpr std::uint8_t kSetRate = 0xB1;
constexpr std::uint8_t kSetAngles = 0x90;
constexpr std::size_t kTelemetrySize = 104;
constexpr std::array<std::uint8_t, 3> kTelemetryPrefix{0x55, 0xAA, 0x68};
constexpr auto kAishengFrameSpacing = 50ms;
constexpr auto kAishengAfterRateSpacing = 65ms;
constexpr int kAishengStopRateRepeats = 3;
constexpr auto kAishengUnlockSettle = 250ms;
constexpr auto kAishengUnlockRetry = 350ms;
constexpr auto kAishengMotionQueueTimeout = 2s;
constexpr auto kAishengAutoLockConfirmGrace = 500ms;
constexpr auto kAishengLensSwitchConfirmTimeout = 1000ms;
constexpr int kAishengAutoWideMaxAttempts = 5;
constexpr auto kDriverWarnLogPeriod = 5s;
constexpr double kAishengRateUnitDegPerSec = 0.1;
constexpr long kAishengMaxRawRate = 100;
constexpr double kAishengMaxRateDegPerSec = kAishengMaxRawRate * kAishengRateUnitDegPerSec;
constexpr auto kJielianDiscreteSpacing = 250ms;

enum class Variant { AishengGimbal, JielianA2416a };

PodFrame encode(std::uint8_t command, long yaw = 0, long pitch = 0, std::uint32_t timestamp_ms = 0) {
    PodFrame frame(45, 0);
    frame[0] = 0xAA;
    frame[1] = 0x55;
    frame[2] = 0x2D;
    frame[3] = command;
    write_u16(frame, 4, static_cast<std::uint16_t>(yaw));
    write_u16(frame, 6, static_cast<std::uint16_t>(pitch));
    write_u32(frame, 40, timestamp_ms);
    frame.back() = checksum(frame, 3);
    return frame;
}

PodFrame encode_at(std::uint8_t command, long parameter1, long parameter2, Clock::time_point now) {
    const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch());
    return encode(command, parameter1, parameter2, static_cast<std::uint32_t>(milliseconds.count()));
}

bool valid(const PodFrame& frame) {
    return frame.size() == kTelemetrySize && frame[0] == kTelemetryPrefix[0] && frame[1] == kTelemetryPrefix[1] &&
           frame[2] == kTelemetryPrefix[2] && frame.back() == checksum(frame, 3);
}

PodTelemetry decode_shared_fast(const PodFrame& frame, Variant variant) {
    const bool tracking = (frame[4] & 0x01) != 0;
    PodTelemetry result;
    if (variant == Variant::AishengGimbal) {
        const unsigned mode = (frame[76] >> 2) & 0x03;
        result.auto_lock_enabled = (mode == 3);
    }
    result.autonomous_detection_enabled = (frame[27] == 1);
    result.tracking_valid = tracking;
    if (tracking) {
        result.pitch_misalignment_deg = read_i16(frame, 17) / 100.0;
        result.yaw_misalignment_deg = read_i16(frame, 19) / 100.0;
    }
    return result;
}

void populate_shared_fields(const PodFrame& frame, Variant variant,
                            std::map<std::string, plane::common::PodStateField>& fields) {
    const bool tracking = (frame[4] & 0x01) != 0;
    const int zoom = frame[76] & 0x03;
    const unsigned mode = (frame[76] >> 2) & 0x03;
    const bool autonomous_enabled = frame[27] == 1;
    const char* modes[] = {"无", "背景锁定", "自主识别", "自动锁定"};
    const char* self_check = "未知";
    switch (frame[3]) {
        case 1: self_check = "正常"; break;
        case 2: self_check = "故障"; break;
        case 3: self_check = "自检中"; break;
        default: break;
    }
    fields.emplace("自检状态", std::string(self_check));
    fields.emplace("跟踪有效", tracking);
    fields.emplace("工作状态字", std::int64_t{frame[4]});
    fields.emplace("视频推流已启用", (frame[4] & 0x80) != 0);
    fields.emplace("自主识别已启用", autonomous_enabled);
    if (variant == Variant::AishengGimbal) {
        fields.emplace("自动锁定已启用", mode == 3);
        fields.emplace("导引头模式", std::string(modes[mode]));
    } else {
        const char* target_type = "未知";
        switch ((frame[4] >> 5) & 0x03) {
            case 0: target_type = "固定目标"; break;
            case 1: target_type = "十字靶"; break;
            case 2: target_type = "飞机/车辆"; break;
            default: break;
        }
        fields.emplace("目标类型", std::string(target_type));
    }
    fields.emplace("设备上电时长（ms）", std::int64_t{read_u32(frame, 99)});
    std::int64_t target_count = 0;
    for (std::size_t offset = 28; offset <= 64; offset += 12) {
        target_count += frame[offset] != 0;
    }
    fields.emplace("有效目标数", target_count);
    if (zoom != 0) {
        fields.emplace("变倍（×）", std::int64_t{1} << (zoom - 1));
    }
    if (tracking) {
        fields.emplace("俯仰失调角（°）", read_i16(frame, 17) / 100.0);
        fields.emplace("偏航失调角（°）", read_i16(frame, 19) / 100.0);
        fields.emplace("波门中心 X（px）", std::int64_t{read_i16(frame, 9)});
        fields.emplace("波门中心 Y（px）", std::int64_t{read_i16(frame, 11)});
        fields.emplace("波门宽度（px）", std::int64_t{read_u16(frame, 77)});
        fields.emplace("波门高度（px）", std::int64_t{read_u16(frame, 79)});
        fields.emplace("跟踪置信度", frame[21] / 10.0);
    }
}

}  // namespace aisheng_frame

namespace zhongke_frame {

constexpr std::uint8_t kDetectionOn = 0x07;
constexpr std::uint8_t kDetectionOff = 0x08;
constexpr std::uint8_t kPointTrack = 0x0D;
constexpr std::uint8_t kAutoTrack = 0x0F;
constexpr std::uint8_t kStopTrack = 0x0E;
constexpr std::uint8_t kElectricLockOn = 0x30;
constexpr std::uint8_t kElectricLockOff = 0x31;
constexpr std::uint8_t kSetRate = 0x24;
constexpr std::uint8_t kSetAngles = 0x26;
constexpr std::size_t kTelemetrySize = 32;
constexpr std::array<std::uint8_t, 2> kTelemetryPrefix{0xEE, 0x16};
constexpr double kZhongkeMaxRateDegPerSec = 3276.7;

PodFrame encode(std::uint8_t command, long yaw = 0, long pitch = 0) {
    PodFrame frame(16, 0);
    frame[0] = 0xEB;
    frame[1] = 0x90;
    frame[2] = command;
    write_u16(frame, 3, static_cast<std::uint16_t>(yaw));
    write_u16(frame, 5, static_cast<std::uint16_t>(pitch));
    frame.back() = checksum(frame, 0);
    return frame;
}

bool valid(const PodFrame& frame) {
    return frame.size() == kTelemetrySize && frame[0] == kTelemetryPrefix[0] && frame[1] == kTelemetryPrefix[1] &&
           frame.back() == checksum(frame, 0);
}

}  // namespace zhongke_frame

// 定长二进制字节流帧提取器：处理 TCP / 串口粘包、拆包与无效字节重同步。
class FrameStreamParser {
   public:
    FrameStreamParser(std::vector<std::uint8_t> prefix, std::size_t frame_size, bool (*validator)(const PodFrame&))
        : prefix_(std::move(prefix)), frame_size_(frame_size), validator_(validator) {}

    void feed(const PodFrame& chunk, std::vector<PodFrame>& out) {
        if (chunk.empty()) {
            return;
        }
        const std::size_t prefix_tail = prefix_.size() > 1 ? prefix_.size() - 1 : 0;
        buffer_.insert(buffer_.end(), chunk.begin(), chunk.end());
        if (buffer_.size() > kMaxBufferBytes) {
            const std::size_t keep = std::max(frame_size_ * 2, prefix_tail);
            if (buffer_.size() > keep) {
                buffer_.erase(buffer_.begin(),
                              buffer_.begin() + static_cast<std::ptrdiff_t>(buffer_.size() - keep));
            }
        }
        while (buffer_.size() >= frame_size_) {
            const auto found = std::search(buffer_.begin(), buffer_.end(), prefix_.begin(), prefix_.end());
            if (found == buffer_.end()) {
                if (buffer_.size() > prefix_tail) {
                    buffer_.erase(buffer_.begin(),
                                  buffer_.begin() + static_cast<std::ptrdiff_t>(buffer_.size() - prefix_tail));
                }
                break;
            }
            if (found != buffer_.begin()) {
                buffer_.erase(buffer_.begin(), found);
            }
            if (buffer_.size() < frame_size_) {
                break;
            }
            PodFrame candidate(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(frame_size_));
            if (!validator_(candidate)) {
                buffer_.erase(buffer_.begin());
                continue;
            }
            buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(frame_size_));
            out.push_back(std::move(candidate));
        }
    }

    void clear() { buffer_.clear(); }

   private:
    static constexpr std::size_t kMaxBufferBytes = 8192;

    std::vector<std::uint8_t> prefix_;
    std::size_t frame_size_;
    bool (*validator_)(const PodFrame&);
    std::vector<std::uint8_t> buffer_;
};

// 会话保活由型号工厂按需提供。UDP 型号使用周期保活，TCP 建连即推送遥测的型号可不配置保活。
struct SessionKeepalive {
    PodFrame frame;
    Clock::duration period;
};

class FramePodDriver : public PodDriver {
   public:
    FramePodDriver(std::unique_ptr<PodTransport> transport, std::optional<SessionKeepalive> keepalive,
                   std::unique_ptr<PodFrameForwarder> forwarder)
        : transport_(std::move(transport)), keepalive_(std::move(keepalive)), forwarder_(std::move(forwarder)) {}

    bool start(std::string& error) override {
        if (!transport_->start(error)) {
            return false;
        }
        if (forwarder_) {
            forwarder_->start();
        }
        return true;
    }

    std::optional<PodTelemetry> tick(Clock::time_point now) override {
        return tick(now, /*include_fields=*/true);
    }

    std::optional<PodTelemetry> tick(Clock::time_point now, bool include_fields) override {
        if (transport_->consume_stream_reset()) {
            on_stream_reset();
        }

        // 若距上一有效帧已超限，先清理断流前陈旧控制队列，避免遥测恢复瞬间误执行延迟动作；
        // 但仅在排空已到达的新遥测后仍无有效帧时才通知传输层断链重连。
        const bool telemetry_timed_out = last_sample_ && !fresh(now);
        if (telemetry_timed_out) {
            last_sample_.reset();
            on_telemetry_lost();
        }

        std::optional<PodTelemetry> latest;
        PodFrame latest_raw_frame;
        int decoded_count = 0;
        for (int reads = 0;
             reads < kMaxFramesPerTick && decoded_count < kMaxFramesPerTick && transport_->receive(rx_chunk_);
             ++reads) {
            rx_frames_.clear();
            extract_frames(rx_chunk_, rx_frames_);
            const PodFrame* batch_latest_frame = nullptr;
            for (const auto& frame : rx_frames_) {
                if (auto sample = decode_fast(frame)) {
                    if (forwarder_) {
                        forwarder_->submit(frame);
                    }
                    last_sample_ = now;
                    latest = std::move(sample);
                    batch_latest_frame = &frame;
                    ++decoded_count;
                }
            }
            if (batch_latest_frame != nullptr) {
                latest_raw_frame.assign(batch_latest_frame->begin(), batch_latest_frame->end());
            }
        }
        if (telemetry_timed_out && !latest) {
            transport_->on_telemetry_timeout(now);
        }

        if (keepalive_ && now >= next_keepalive_) {
            std::string error;
            if (!send(keepalive_->frame, error) &&
                (error != last_keepalive_error_ || now >= next_keepalive_warn_)) {
                SPDLOG_WARN("吊舱保活帧发送失败：{}", error.empty() ? std::string("未知错误") : error);
                last_keepalive_error_ = error;
                next_keepalive_warn_ = now + aisheng_frame::kDriverWarnLogPeriod;
            }
            next_keepalive_ = now + keepalive_->period;
        }

        if (latest && !latest_raw_frame.empty()) {
            if (include_fields && latest->fields_decoder != nullptr) {
                latest->fields_decoder(latest_raw_frame, latest->fields);
            }
            latest->raw_frame = std::move(latest_raw_frame);
        }
        after_receive(now);
        return latest;
    }

    std::string consume_deferred_error() override {
        std::string out = std::move(deferred_error_);
        deferred_error_.clear();
        return out;
    }

    void set_rx_notify(std::function<void()> callback) override { transport_->set_rx_notify(std::move(callback)); }

    void stop() override {
        if (forwarder_) {
            forwarder_->stop();
        }
        transport_->stop();
        next_keepalive_ = Clock::time_point::min();
        next_keepalive_warn_ = Clock::time_point::min();
        last_keepalive_error_.clear();
        deferred_error_.clear();
        last_sample_.reset();
        on_stream_reset();
        on_telemetry_lost();
    }

   protected:
    bool is_stream_transport() const { return transport_->is_stream(); }

    bool fresh(Clock::time_point now) const { return last_sample_ && now - *last_sample_ < kTelemetryTimeout; }

    bool send(const PodFrame& frame, std::string& error) { return transport_->send(frame, error); }

    void record_deferred_error(std::string error) {
        if (!error.empty()) {
            deferred_error_ = std::move(error);
        }
    }

    bool apply_non_motion(const PodCommand& command, Clock::time_point now, std::string& error) {
        if (command.type == PodCommandType::LockClickTarget &&
            !valid_normalized_point(command.targetX, command.targetY)) {
            error = "点选目标坐标必须为 [0, 1] 范围内的有限数值";
            return false;
        }
        if (!fresh(now)) {
            error = "吊舱遥测未就绪";
            return false;
        }
        switch (command.type) {
            case PodCommandType::LockClickTarget: {
                const auto point = normalized_to_top_left_px(command.targetX, command.targetY);
                return lock_target(point.x, point.y, now, error);
            }
            case PodCommandType::AutoLockTarget:
                return auto_lock_target(now, error);
            case PodCommandType::UnlockTarget:
                return unlock_target(now, error);
            case PodCommandType::EnableDetection:
                return set_detection(true, now, error);
            case PodCommandType::DisableDetection:
                return set_detection(false, now, error);
            case PodCommandType::EnableElectricLock:
                return set_electric_lock(true, now, error);
            case PodCommandType::DisableElectricLock:
                return set_electric_lock(false, now, error);
            case PodCommandType::SwitchToWideLens:
                return set_lens_mode(false, now, error);
            case PodCommandType::SwitchToTeleLens:
                return set_lens_mode(true, now, error);
            default:
                error = "不支持的吊舱控制指令";
                return false;
        }
    }

   private:
    virtual std::optional<PodTelemetry> decode_fast(const PodFrame& frame) = 0;
    virtual bool lock_target(long, long, Clock::time_point, std::string& error) {
        error = "该型号不支持点选锁定";
        return false;
    }
    virtual bool auto_lock_target(Clock::time_point, std::string& error) {
        error = "该型号不支持自动锁定";
        return false;
    }
    virtual bool unlock_target(Clock::time_point, std::string& error) {
        error = "该型号不支持取消锁定";
        return false;
    }
    virtual bool set_detection(bool, Clock::time_point, std::string& error) {
        error = "该型号不支持目标检测控制";
        return false;
    }
    virtual bool set_electric_lock(bool, Clock::time_point, std::string& error) {
        error = "该型号不支持电锁控制";
        return false;
    }
    virtual bool set_lens_mode(bool, Clock::time_point, std::string& error) {
        error = "该型号不支持长短焦镜头切换";
        return false;
    }
    virtual void extract_frames(PodFrame& chunk, std::vector<PodFrame>& out) { out.push_back(std::move(chunk)); }
    virtual void on_stream_reset() {}
    virtual void on_telemetry_lost() {}
    virtual void after_receive(Clock::time_point) {}

    std::unique_ptr<PodTransport> transport_;
    std::optional<SessionKeepalive> keepalive_;
    std::unique_ptr<PodFrameForwarder> forwarder_;
    Clock::time_point next_keepalive_ = Clock::time_point::min();
    Clock::time_point next_keepalive_warn_ = Clock::time_point::min();
    std::string last_keepalive_error_;
    std::string deferred_error_;
    std::optional<Clock::time_point> last_sample_;
    PodFrame rx_chunk_;
    std::vector<PodFrame> rx_frames_;
};

std::string trim_ini(const std::string& text) {
    const auto begin = text.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos) {
        return {};
    }
    const auto end = text.find_last_not_of(" \t\r\n");
    return text.substr(begin, end - begin + 1);
}

std::string strip_ini_comment(const std::string& text) {
    for (std::size_t index = 0; index < text.size(); ++index) {
        if ((text[index] == '#' || text[index] == ';') &&
            (index == 0 || std::isspace(static_cast<unsigned char>(text[index - 1])))) {
            return text.substr(0, index);
        }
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

class MovingPodDriver : public FramePodDriver {
   public:
    MovingPodDriver(std::unique_ptr<PodTransport> transport, std::optional<SessionKeepalive> keepalive,
                    PodMotionLimits limits, std::unique_ptr<PodFrameForwarder> forwarder)
        : FramePodDriver(std::move(transport), std::move(keepalive), std::move(forwarder)), limits_(limits) {}

    plane::common::SeekerType seeker_type() const override {
        return plane::common::SeekerType::TwoAxisGimbal;
    }

    bool apply(const PodCommand& command, Clock::time_point now, std::string& error) override {
        if (is_non_motion_command(command.type)) {
            return apply_non_motion(command, now, error);
        }
        if (command.type == PodCommandType::SetRate) {
            if (!std::isfinite(command.yawRate_deg_s) || !std::isfinite(command.pitchRate_deg_s)) {
                error = "吊舱转速必须是有限数值";
                return false;
            }
            if ((command.yawRate_deg_s != 0.0 || command.pitchRate_deg_s != 0.0) && !fresh(now)) {
                error = "吊舱遥测未就绪";
                return false;
            }
            return set_rate(
                std::clamp(command.yawRate_deg_s, -limits_.max_yaw_rate_deg_s, limits_.max_yaw_rate_deg_s),
                std::clamp(command.pitchRate_deg_s, -limits_.max_pitch_rate_deg_s, limits_.max_pitch_rate_deg_s), now,
                error);
        }

        if (!fresh(now)) {
            error = "吊舱遥测未就绪";
            return false;
        }
        double yaw = command.yaw_deg;
        double pitch = command.pitch_deg;
        switch (command.type) {
            case PodCommandType::ZeroPitch:
                yaw = measured_yaw_;
                pitch = 0.0;
                break;
            case PodCommandType::ZeroYaw:
                yaw = 0.0;
                pitch = measured_pitch_;
                break;
            case PodCommandType::SetAngles:
                break;
            default:
                error = "不支持的吊舱控制指令";
                return false;
        }
        return apply_angles(yaw, pitch, now, /*exit_auto_lock_if_active=*/true, error);
    }

    bool apply_task_angles(double yaw_deg, double pitch_deg, Clock::time_point now, std::string& error) override {
        return apply_angles(yaw_deg, pitch_deg, now, /*exit_auto_lock_if_active=*/false, error);
    }

   protected:
    void set_measurement(PodTelemetry& telemetry, double yaw, double pitch, double yaw_rate, double pitch_rate,
                         std::optional<double> los_yaw_rate = std::nullopt,
                         std::optional<double> los_pitch_rate = std::nullopt) {
        measured_yaw_ = yaw;
        measured_pitch_ = pitch;
        telemetry.gimbal = PodGimbalTelemetry{yaw, pitch, yaw_rate, pitch_rate, los_yaw_rate, los_pitch_rate};
    }

   private:
    bool apply_angles(double yaw, double pitch, Clock::time_point now, bool exit_auto_lock_if_active,
                      std::string& error) {
        if (!fresh(now)) {
            error = "吊舱遥测未就绪";
            return false;
        }
        if (!std::isfinite(yaw) || !std::isfinite(pitch) || yaw < limits_.min_yaw_deg || yaw > limits_.max_yaw_deg ||
            pitch < limits_.min_pitch_deg || pitch > limits_.max_pitch_deg) {
            error = "指定吊舱角度超出机械限位";
            return false;
        }
        return set_angles(yaw, pitch, now, error, exit_auto_lock_if_active);
    }

    virtual bool set_rate(double yaw, double pitch, Clock::time_point now, std::string& error) = 0;
    virtual bool set_angles(double yaw, double pitch, Clock::time_point now, std::string& error,
                            bool exit_auto_lock_if_active) = 0;

    PodMotionLimits limits_;
    double measured_yaw_ = 0.0;
    double measured_pitch_ = 0.0;
};

class AishengGimbalDriver final : public MovingPodDriver {
   public:
    AishengGimbalDriver(std::unique_ptr<PodTransport> transport, std::optional<SessionKeepalive> keepalive,
                        PodMotionLimits limits, std::unique_ptr<PodFrameForwarder> forwarder)
        : MovingPodDriver(std::move(transport), std::move(keepalive), limits, std::move(forwarder)) {}

    bool has_pending_commands() const override { return !tx_queue_.empty(); }

    bool consume_pending_tx_completed() override {
        const bool completed = pending_tx_completed_;
        pending_tx_completed_ = false;
        return completed;
    }

   private:
    enum class ServoState { Unknown, Locked, Ready };
    enum class LensState { Unknown, Wide, Tele };

    struct QueuedFrame {
        PodFrame frame;
        bool requires_ready = false;
        bool enters_auto_lock = false;
        bool exits_auto_lock = false;
        bool stop_rate = false;
        Clock::time_point deadline = Clock::time_point::max();
    };

    void extract_frames(PodFrame& chunk, std::vector<PodFrame>& out) override { stream_parser_.feed(chunk, out); }

    void on_stream_reset() override {
        stream_parser_.clear();
        reset_lens_state_for_reconnect();
    }

    static void decode_fields(const PodFrame& frame, std::map<std::string, plane::common::PodStateField>& fields) {
        if (!aisheng_frame::valid(frame)) {
            return;
        }
        aisheng_frame::populate_shared_fields(frame, aisheng_frame::Variant::AishengGimbal, fields);
        populate_gimbal_fields(read_i16(frame, 7) / 100.0, read_i16(frame, 5) / 100.0,
                               read_i16(frame, 15) / 100.0, read_i16(frame, 13) / 100.0, fields);
        fields.emplace("俯仰视线角速度（°/s）", read_i16(frame, 22) / 100.0);
        fields.emplace("偏航视线角速度（°/s）", read_i16(frame, 24) / 100.0);
        const unsigned lens = (frame[4] >> 3) & 0x03;
        const char* lens_name = "未知";
        switch (lens) {
            case 1: lens_name = "广角"; break;
            case 2: lens_name = "长焦"; break;
            default: break;
        }
        fields.emplace("活动镜头", std::string(lens_name));
        const unsigned servo = (frame[26] >> 5) & 0x07;
        const char* servo_state = "未知";
        switch (servo) {
            case 0: servo_state = "归中电锁"; break;
            case 1: servo_state = "电锁"; break;
            case 2: servo_state = "收藏电锁"; break;
            case 3: servo_state = "地理跟踪"; break;
            case 4: servo_state = "自稳"; break;
            case 5: servo_state = "随动"; break;
            case 6: servo_state = "跟踪"; break;
            default: break;
        }
        fields.emplace("伺服状态", std::string(servo_state));
    }

    std::optional<PodTelemetry> decode_fast(const PodFrame& frame) override {
        if (!aisheng_frame::valid(frame)) {
            return std::nullopt;
        }
        auto telemetry = aisheng_frame::decode_shared_fast(frame, aisheng_frame::Variant::AishengGimbal);
        set_measurement(telemetry, read_i16(frame, 7) / 100.0, read_i16(frame, 5) / 100.0,
                        read_i16(frame, 15) / 100.0, read_i16(frame, 13) / 100.0,
                        read_i16(frame, 24) / 100.0, read_i16(frame, 22) / 100.0);
        const unsigned lens = (frame[4] >> 3) & 0x03;
        if (lens == 1) {
            active_lens_ = LensState::Wide;
        } else if (lens == 2) {
            active_lens_ = LensState::Tele;
        } else {
            active_lens_ = LensState::Unknown;
        }
        if (in_flight_lens_ && active_lens_ == *in_flight_lens_) {
            in_flight_lens_.reset();
            lens_switch_sent_at_ = Clock::time_point::min();
        }
        const unsigned servo = (frame[26] >> 5) & 0x07;
        servo_raw_ = servo;
        self_check_busy_ = (frame[3] == 3);
        if (servo <= 2) {
            servo_state_ = ServoState::Locked;
        } else if (servo <= 6) {
            servo_state_ = ServoState::Ready;
        } else {
            servo_state_ = ServoState::Unknown;
        }
        if (telemetry.tracking_valid) {
            pending_task_angles_.reset();
        }
        last_decoded_auto_lock_ = telemetry.auto_lock_enabled;
        telemetry.fields_decoder = &AishengGimbalDriver::decode_fields;
        return telemetry;
    }

    bool set_rate(double yaw, double pitch, Clock::time_point now, std::string& error) override {
        const double clamped_yaw =
            std::clamp(yaw, -aisheng_frame::kAishengMaxRateDegPerSec, aisheng_frame::kAishengMaxRateDegPerSec);
        const double clamped_pitch =
            std::clamp(pitch, -aisheng_frame::kAishengMaxRateDegPerSec, aisheng_frame::kAishengMaxRateDegPerSec);
        const long raw_yaw = std::clamp(std::lround(clamped_yaw / aisheng_frame::kAishengRateUnitDegPerSec),
                                        -aisheng_frame::kAishengMaxRawRate, aisheng_frame::kAishengMaxRawRate);
        const long raw_pitch = std::clamp(std::lround(clamped_pitch / aisheng_frame::kAishengRateUnitDegPerSec),
                                          -aisheng_frame::kAishengMaxRawRate, aisheng_frame::kAishengMaxRawRate);
        const bool is_stop = raw_yaw == 0 && raw_pitch == 0;
        if (!is_stop && servo_state_ == ServoState::Unknown) {
            error = "艾晟伺服状态未知";
            return false;
        }
        prepare_manual_queue(now);
        const auto frame = aisheng_frame::encode_at(aisheng_frame::kSetRate, raw_yaw, raw_pitch, now);
        const int count = (is_stop && (rate_motion_sent_ || servo_raw_ == 5)) ? aisheng_frame::kAishengStopRateRepeats : 1;
        if (is_stop) {
            rate_motion_sent_ = false;
        }
        for (int index = 0; index < count; ++index) {
            tx_queue_.push_back(QueuedFrame{frame, /*requires_ready=*/!is_stop,
                                            /*enters_auto_lock=*/false, /*exits_auto_lock=*/false,
                                            /*stop_rate=*/is_stop,
                                            is_stop ? Clock::time_point::max() : now + 500ms});
        }
        return pump_tx(now, error, /*from_apply=*/true);
    }

    bool set_angles(double yaw, double pitch, Clock::time_point now, std::string& error,
                    bool exit_auto_lock_if_active) override {
        if (servo_state_ == ServoState::Unknown) {
            error = "艾晟伺服状态未知";
            return false;
        }
        const auto frame = aisheng_frame::encode_at(aisheng_frame::kSetAngles, std::lround(yaw * 100.0),
                                                    std::lround(pitch * 100.0), now);
        if (!exit_auto_lock_if_active) {
            // 中制导任务角度写入独立最新值槽位，不打断正在排队的自动锁定序列。
            pending_task_angles_ = frame;
            return pump_tx(now, error, /*from_apply=*/true);
        }
        prepare_manual_queue(now);
        tx_queue_.push_back(QueuedFrame{frame, /*requires_ready=*/true,
                                        /*enters_auto_lock=*/false, /*exits_auto_lock=*/false,
                                        /*stop_rate=*/false, now + aisheng_frame::kAishengMotionQueueTimeout});
        return pump_tx(now, error, /*from_apply=*/true);
    }

    bool lock_target(long x, long y, Clock::time_point now, std::string& error) override {
        if (servo_state_ == ServoState::Unknown) {
            error = "艾晟伺服状态未知";
            return false;
        }
        prepare_manual_queue(now);
        tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kPointLock, x, y, now),
                                        /*requires_ready=*/true,
                                        /*enters_auto_lock=*/false, /*exits_auto_lock=*/false,
                                        /*stop_rate=*/false, now + aisheng_frame::kAishengMotionQueueTimeout});
        return pump_tx(now, error, /*from_apply=*/true);
    }

    bool auto_lock_target(Clock::time_point now, std::string& error) override {
        if (servo_state_ == ServoState::Unknown) {
            error = "艾晟伺服状态未知";
            return false;
        }
        retain_only_stop_rate();
        // 真实艾晟导引头必须先开启 0x3F 自主识别，间隔 >=45ms 后再下发 0x5F 自动锁定。
        tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kDetectionOn, 0, 0, now),
                                        /*requires_ready=*/false,
                                        /*enters_auto_lock=*/false, /*exits_auto_lock=*/false,
                                        /*stop_rate=*/false, now + aisheng_frame::kAishengMotionQueueTimeout});
        tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kAutoLock, 0, 0, now),
                                        /*requires_ready=*/true,
                                        /*enters_auto_lock=*/true, /*exits_auto_lock=*/false,
                                        /*stop_rate=*/false, now + aisheng_frame::kAishengMotionQueueTimeout});
        return pump_tx(now, error, /*from_apply=*/true);
    }

    bool unlock_target(Clock::time_point now, std::string& error) override {
        const bool already_unlocking = std::any_of(
            tx_queue_.begin(), tx_queue_.end(),
            [](const QueuedFrame& item) { return item.frame.size() > 3 && item.frame[3] == aisheng_frame::kCancelLock; });
        if (already_unlocking) {
            return pump_tx(now, error, /*from_apply=*/true);
        }
        clear_pending(/*preserve_stop_rate=*/true);
        tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kAutoLockOff, 0, 0, now),
                                        /*requires_ready=*/false,
                                        /*enters_auto_lock=*/false, /*exits_auto_lock=*/true,
                                        /*stop_rate=*/false, Clock::time_point::max()});
        tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kCancelLock, 0, 0, now),
                                        /*requires_ready=*/false,
                                        /*enters_auto_lock=*/false, /*exits_auto_lock=*/false,
                                        /*stop_rate=*/false, Clock::time_point::max()});
        return pump_tx(now, error, /*from_apply=*/true);
    }

    bool set_detection(bool enabled, Clock::time_point now, std::string& error) override {
        if (!enabled) {
            prepare_manual_queue(now, /*preserve_stop_rate=*/true);
            tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kDetectionOff, 0, 0, now),
                                            /*requires_ready=*/false,
                                            /*enters_auto_lock=*/false, /*exits_auto_lock=*/false,
                                            /*stop_rate=*/false, Clock::time_point::max()});
            return pump_tx(now, error, /*from_apply=*/true);
        }
        const bool already_queued = std::any_of(
            tx_queue_.begin(), tx_queue_.end(), [](const QueuedFrame& item) {
                return item.frame.size() > 3 && item.frame[3] == aisheng_frame::kDetectionOn;
            });
        if (!already_queued) {
            tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kDetectionOn, 0, 0, now),
                                            /*requires_ready=*/false,
                                            /*enters_auto_lock=*/false, /*exits_auto_lock=*/false,
                                            /*stop_rate=*/false, Clock::time_point::max()});
        }
        return pump_tx(now, error, /*from_apply=*/true);
    }

    bool set_electric_lock(bool enabled, Clock::time_point now, std::string& error) override {
        clear_pending();
        if (enabled && auto_lock_active_) {
            tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kAutoLockOff, 0, 0, now),
                                            /*requires_ready=*/false,
                                            /*enters_auto_lock=*/false, /*exits_auto_lock=*/true,
                                            /*stop_rate=*/false, Clock::time_point::max()});
        }
        const auto command = enabled ? aisheng_frame::kElectricLockOn : aisheng_frame::kElectricLockOff;
        tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(command, 0, 0, now),
                                        /*requires_ready=*/false,
                                        /*enters_auto_lock=*/false, /*exits_auto_lock=*/false,
                                        /*stop_rate=*/false, Clock::time_point::max()});
        return pump_tx(now, error, /*from_apply=*/true);
    }

    bool set_lens_mode(bool tele, Clock::time_point now, std::string& error) override {
        initial_wide_pending_ = false;
        auto_wide_attempts_ = 0;
        expire_in_flight_lens(now);
        if (active_lens_ == LensState::Unknown) {
            error = "艾晟当前活动镜头状态未知";
            return false;
        }
        const LensState target = tele ? LensState::Tele : LensState::Wide;
        const LensState effective = in_flight_lens_.value_or(active_lens_);
        if (effective == target) {
            return true;
        }
        if (active_lens_ == target && lens_switch_sent_at_ == Clock::time_point::min() && has_queued_lens_switch()) {
            tx_queue_.erase(std::remove_if(tx_queue_.begin(), tx_queue_.end(),
                                           [](const QueuedFrame& item) {
                                               return item.frame.size() > 3 &&
                                                      item.frame[3] == aisheng_frame::kDetectorSwitch;
                                           }),
                            tx_queue_.end());
            in_flight_lens_.reset();
            return true;
        }
        prepare_manual_queue(now, /*preserve_stop_rate=*/true);
        tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kDetectorSwitch, 0, 0, now),
                                        /*requires_ready=*/false,
                                        /*enters_auto_lock=*/false, /*exits_auto_lock=*/false,
                                        /*stop_rate=*/false, now + aisheng_frame::kAishengMotionQueueTimeout});
        in_flight_lens_ = target;
        lens_switch_sent_at_ = Clock::time_point::min();
        return pump_tx(now, error, /*from_apply=*/true);
    }

    bool has_queued_lens_switch() const {
        return std::any_of(tx_queue_.begin(), tx_queue_.end(), [](const QueuedFrame& item) {
            return item.frame.size() > 3 && item.frame[3] == aisheng_frame::kDetectorSwitch;
        });
    }

    void sync_in_flight_lens_after_queue_drop() {
        if (in_flight_lens_ && lens_switch_sent_at_ == Clock::time_point::min() && !has_queued_lens_switch()) {
            in_flight_lens_.reset();
        }
    }

    void expire_in_flight_lens(Clock::time_point now) {
        if (in_flight_lens_ && !has_queued_lens_switch() && lens_switch_sent_at_ != Clock::time_point::min() &&
            now - lens_switch_sent_at_ >= aisheng_frame::kAishengLensSwitchConfirmTimeout) {
            in_flight_lens_.reset();
            lens_switch_sent_at_ = Clock::time_point::min();
        }
    }

    void reset_lens_state_for_reconnect() {
        active_lens_ = LensState::Unknown;
        in_flight_lens_.reset();
        lens_switch_sent_at_ = Clock::time_point::min();
        initial_wide_pending_ = true;
        auto_wide_attempts_ = 0;
    }

    void prepare_manual_queue(Clock::time_point now, bool preserve_stop_rate = false) {
        clear_pending(preserve_stop_rate);
        if (auto_lock_active_) {
            tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kAutoLockOff, 0, 0, now),
                                            /*requires_ready=*/false,
                                            /*enters_auto_lock=*/false, /*exits_auto_lock=*/true,
                                            /*stop_rate=*/false, Clock::time_point::max()});
        }
    }

    void retain_only_stop_rate() {
        tx_queue_.erase(std::remove_if(tx_queue_.begin(), tx_queue_.end(),
                                       [](const QueuedFrame& item) { return !item.stop_rate; }),
                        tx_queue_.end());
        sync_in_flight_lens_after_queue_drop();
    }

    void clear_pending(bool preserve_stop_rate = false) {
        if (preserve_stop_rate) {
            retain_only_stop_rate();
        } else {
            tx_queue_.clear();
            sync_in_flight_lens_after_queue_drop();
        }
        pending_task_angles_.reset();
        pending_tx_completed_ = false;
    }

    bool spacing_ready(Clock::time_point now) const {
        if (!last_tx_) {
            return true;
        }
        const auto required_spacing = (last_tx_command_ == aisheng_frame::kSetRate)
                                          ? aisheng_frame::kAishengAfterRateSpacing
                                          : aisheng_frame::kAishengFrameSpacing;
        return now - *last_tx_ >= required_spacing;
    }

    bool servo_ready_for_motion(Clock::time_point now) const {
        return servo_state_ == ServoState::Ready && !self_check_busy_ && now >= unlock_ready_after_;
    }

    void record_frame_sent(const PodFrame& frame, Clock::time_point now) {
        last_tx_ = now;
        if (frame.size() > 3) {
            last_tx_command_ = frame[3];
            if (frame[3] == aisheng_frame::kSetRate) {
                const bool zero_rate = frame.size() >= 8 && frame[4] == 0 && frame[5] == 0 && frame[6] == 0 && frame[7] == 0;
                rate_motion_sent_ = !zero_rate;
            } else if (frame[3] == aisheng_frame::kSetAngles || frame[3] == aisheng_frame::kElectricLockOn) {
                rate_motion_sent_ = false;
            }
            if (frame[3] == aisheng_frame::kElectricLockOff) {
                unlock_ready_after_ = now + aisheng_frame::kAishengUnlockSettle;
                next_unlock_ = now + aisheng_frame::kAishengUnlockRetry;
            } else if (frame[3] == aisheng_frame::kElectricLockOn) {
                next_unlock_ = Clock::time_point::min();
            } else if (frame[3] == aisheng_frame::kDetectorSwitch) {
                lens_switch_sent_at_ = now;
            }
        }
    }

    bool send_unlock_if_due(Clock::time_point now, std::string& error, bool from_apply) {
        if (now < next_unlock_) {
            return true;
        }
        const auto unlock_frame = aisheng_frame::encode_at(aisheng_frame::kElectricLockOff, 0, 0, now);
        if (!send(unlock_frame, error)) {
            if (!from_apply) {
                SPDLOG_WARN("艾晟解除电锁控制帧发送失败，取消待发指令：{}", error);
                record_deferred_error(error);
            }
            return false;
        }
        record_frame_sent(unlock_frame, now);
        return true;
    }

    bool pump_tx(Clock::time_point now, std::string& error, bool from_apply) {
        while (!tx_queue_.empty()) {
            const auto& head = tx_queue_.front();
            const bool expired = now >= head.deadline;
            const bool unready = head.requires_ready && (!fresh(now) || servo_state_ == ServoState::Unknown);
            if (expired || unready) {
                const unsigned cmd = head.frame.size() > 3 ? static_cast<unsigned>(head.frame[3]) : 0U;
                if (now >= next_drop_warn_) {
                    SPDLOG_WARN("艾晟待发控制帧已丢弃: cmd=0x{:02X} reason={}", cmd,
                                expired ? "队列超时" : "伺服或遥测未就绪");
                    next_drop_warn_ = now + aisheng_frame::kDriverWarnLogPeriod;
                }
                tx_queue_.pop_front();
                sync_in_flight_lens_after_queue_drop();
                continue;
            }
            break;
        }

        if (!tx_queue_.empty()) {
            if (!spacing_ready(now)) {
                return true;
            }
            const auto& head = tx_queue_.front();
            if (head.requires_ready) {
                if (servo_state_ == ServoState::Locked) {
                    if (!send_unlock_if_due(now, error, from_apply)) {
                        tx_queue_.clear();
                        sync_in_flight_lens_after_queue_drop();
                        pending_tx_completed_ = false;
                        return false;
                    }
                    return true;
                }
                if (!servo_ready_for_motion(now)) {
                    return true;
                }
            }
            if (!send(head.frame, error)) {
                if (!from_apply) {
                    SPDLOG_WARN("艾晟待发控制帧发送失败，取消剩余发送：{}", error);
                    record_deferred_error(error);
                }
                tx_queue_.clear();
                sync_in_flight_lens_after_queue_drop();
                pending_tx_completed_ = false;
                return false;
            }
            record_frame_sent(head.frame, now);
            if (head.enters_auto_lock) {
                auto_lock_active_ = true;
                auto_lock_entered_at_ = now;
                auto_lock_exited_at_ = Clock::time_point::min();
            }
            if (head.exits_auto_lock) {
                auto_lock_active_ = false;
                auto_lock_entered_at_ = Clock::time_point::min();
                auto_lock_exited_at_ = now;
            }
            tx_queue_.pop_front();
            if (tx_queue_.empty()) {
                pending_tx_completed_ = true;
            }
            return true;
        }

        if (!pending_task_angles_) {
            return true;
        }
        if (!fresh(now) || servo_state_ == ServoState::Unknown) {
            pending_task_angles_.reset();
            return true;
        }
        if (!spacing_ready(now)) {
            return true;
        }
        if (servo_state_ == ServoState::Locked) {
            if (!send_unlock_if_due(now, error, from_apply)) {
                pending_task_angles_.reset();
                return false;
            }
            return true;
        }
        if (!servo_ready_for_motion(now)) {
            return true;
        }
        if (!send(*pending_task_angles_, error)) {
            if (!from_apply) {
                SPDLOG_WARN("艾晟任务角度控制帧发送失败：{}", error);
                record_deferred_error(error);
            }
            pending_task_angles_.reset();
            return false;
        }
        record_frame_sent(*pending_task_angles_, now);
        pending_task_angles_.reset();
        return true;
    }

    void on_telemetry_lost() override {
        servo_state_ = ServoState::Unknown;
        servo_raw_ = 7;
        self_check_busy_ = false;
        rate_motion_sent_ = false;
        last_tx_command_ = 0;
        clear_pending();
        auto_lock_active_ = false;
        auto_lock_entered_at_ = Clock::time_point::min();
        auto_lock_exited_at_ = Clock::time_point::min();
        last_decoded_auto_lock_.reset();
        next_unlock_ = Clock::time_point::min();
        unlock_ready_after_ = Clock::time_point::min();
        reset_lens_state_for_reconnect();
    }

    void after_receive(Clock::time_point now) override {
        expire_in_flight_lens(now);
        if (last_decoded_auto_lock_.has_value()) {
            const bool reported_enabled = *last_decoded_auto_lock_;
            last_decoded_auto_lock_.reset();
            if (!reported_enabled && auto_lock_active_) {
                const bool has_enter_queued = std::any_of(
                    tx_queue_.begin(), tx_queue_.end(),
                    [](const QueuedFrame& item) { return item.enters_auto_lock; });
                const bool past_confirm_grace =
                    auto_lock_entered_at_ == Clock::time_point::min() ||
                    now - auto_lock_entered_at_ >= aisheng_frame::kAishengAutoLockConfirmGrace;
                if (!has_enter_queued && past_confirm_grace) {
                    auto_lock_active_ = false;
                    auto_lock_entered_at_ = Clock::time_point::min();
                }
            } else if (reported_enabled && !auto_lock_active_) {
                const bool has_exit_queued = std::any_of(
                    tx_queue_.begin(), tx_queue_.end(),
                    [](const QueuedFrame& item) { return item.exits_auto_lock; });
                const bool past_exit_grace =
                    auto_lock_exited_at_ == Clock::time_point::min() ||
                    now - auto_lock_exited_at_ >= aisheng_frame::kAishengAutoLockConfirmGrace;
                if (!has_exit_queued && past_exit_grace) {
                    auto_lock_active_ = true;
                    auto_lock_exited_at_ = Clock::time_point::min();
                }
            }
        }
        if (initial_wide_pending_ && fresh(now)) {
            if (active_lens_ == LensState::Wide) {
                if (auto_wide_attempts_ > 0) {
                    SPDLOG_INFO("艾晟导引头已确认切换至短焦（广角）模式: attempts={}", auto_wide_attempts_);
                }
                initial_wide_pending_ = false;
                auto_wide_attempts_ = 0;
            } else if (active_lens_ == LensState::Tele && !in_flight_lens_ && !has_queued_lens_switch()) {
                if (auto_wide_attempts_ < aisheng_frame::kAishengAutoWideMaxAttempts) {
                    ++auto_wide_attempts_;
                    tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kDetectorSwitch, 0, 0, now),
                                                    /*requires_ready=*/false,
                                                    /*enters_auto_lock=*/false, /*exits_auto_lock=*/false,
                                                    /*stop_rate=*/false,
                                                    now + aisheng_frame::kAishengMotionQueueTimeout});
                    in_flight_lens_ = LensState::Wide;
                    lens_switch_sent_at_ = Clock::time_point::min();
                    SPDLOG_INFO("艾晟导引头建连处于长焦模式，自动下发 0x53 切换至短焦（广角）模式: attempt={}",
                                auto_wide_attempts_);
                } else {
                    initial_wide_pending_ = false;
                    SPDLOG_WARN("艾晟导引头建连自动切换短焦（广角）模式未获遥测确认，已停止重试: attempts={}",
                                auto_wide_attempts_);
                }
            }
        }
        std::string error;
        pump_tx(now, error, /*from_apply=*/false);
    }

    FrameStreamParser stream_parser_{
        std::vector<std::uint8_t>(aisheng_frame::kTelemetryPrefix.begin(), aisheng_frame::kTelemetryPrefix.end()),
        aisheng_frame::kTelemetrySize, &aisheng_frame::valid};
    ServoState servo_state_ = ServoState::Unknown;
    LensState active_lens_ = LensState::Unknown;
    std::optional<LensState> in_flight_lens_;
    Clock::time_point lens_switch_sent_at_ = Clock::time_point::min();
    bool initial_wide_pending_ = true;
    int auto_wide_attempts_ = 0;
    unsigned servo_raw_ = 7;
    bool self_check_busy_ = false;
    bool rate_motion_sent_ = false;
    std::uint8_t last_tx_command_ = 0;
    std::deque<QueuedFrame> tx_queue_;
    std::optional<PodFrame> pending_task_angles_;
    bool auto_lock_active_ = false;
    Clock::time_point auto_lock_entered_at_ = Clock::time_point::min();
    Clock::time_point auto_lock_exited_at_ = Clock::time_point::min();
    std::optional<bool> last_decoded_auto_lock_;
    bool pending_tx_completed_ = false;
    std::optional<Clock::time_point> last_tx_;
    Clock::time_point next_unlock_ = Clock::time_point::min();
    Clock::time_point unlock_ready_after_ = Clock::time_point::min();
    Clock::time_point next_drop_warn_ = Clock::time_point::min();
};

class JielianA2416aDriver final : public FramePodDriver {
   public:
    using FramePodDriver::FramePodDriver;

    plane::common::SeekerType seeker_type() const override {
        return plane::common::SeekerType::Strapdown;
    }

    bool has_pending_commands() const override { return !tx_queue_.empty(); }

    bool consume_pending_tx_completed() override {
        const bool completed = pending_tx_completed_;
        pending_tx_completed_ = false;
        return completed;
    }

    bool apply(const PodCommand& command, Clock::time_point now, std::string& error) override {
        if (is_non_motion_command(command.type)) {
            return apply_non_motion(command, now, error);
        }
        error = "捷联 A2416A 不支持机械转动";
        return false;
    }

   private:
    struct QueuedFrame {
        PodFrame frame;
        bool enters_auto_lock = false;
        bool exits_auto_lock = false;
    };

    void extract_frames(PodFrame& chunk, std::vector<PodFrame>& out) override { stream_parser_.feed(chunk, out); }

    void on_stream_reset() override {
        stream_parser_.clear();
        autonomous_detection_enabled_ = false;
    }

    static void decode_fields(const PodFrame& frame, std::map<std::string, plane::common::PodStateField>& fields) {
        if (!aisheng_frame::valid(frame)) {
            return;
        }
        aisheng_frame::populate_shared_fields(frame, aisheng_frame::Variant::JielianA2416a, fields);
    }

    std::optional<PodTelemetry> decode_fast(const PodFrame& frame) override {
        if (!aisheng_frame::valid(frame)) {
            return std::nullopt;
        }
        auto telemetry = aisheng_frame::decode_shared_fast(frame, aisheng_frame::Variant::JielianA2416a);
        autonomous_detection_enabled_ = telemetry.autonomous_detection_enabled.value_or(false);
        telemetry.fields_decoder = &JielianA2416aDriver::decode_fields;
        return telemetry;
    }

    bool lock_target(long x, long y, Clock::time_point now, std::string& error) override {
        clear_pending();
        if (auto_lock_active_) {
            tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kAutoLockOff, 0, 0, now),
                                            /*enters_auto_lock=*/false, /*exits_auto_lock=*/true});
        }
        tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kPointLock, x, y, now),
                                        /*enters_auto_lock=*/false, /*exits_auto_lock=*/false});
        return pump_tx(now, error, /*from_apply=*/true);
    }

    bool auto_lock_target(Clock::time_point now, std::string& error) override {
        const bool already_queued = std::any_of(
            tx_queue_.begin(), tx_queue_.end(), [](const QueuedFrame& item) { return item.enters_auto_lock; });
        if (already_queued) {
            return pump_tx(now, error, /*from_apply=*/true);
        }
        clear_pending();
        // 捷联实机重复发送 0x3F 会立即打断跟踪；仅当遥测尚未确认开启自主识别时先发 0x3F。
        if (!autonomous_detection_enabled_) {
            tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kDetectionOn, 0, 0, now),
                                            /*enters_auto_lock=*/false, /*exits_auto_lock=*/false});
        }
        tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kAutoLock, 0, 0, now),
                                        /*enters_auto_lock=*/true, /*exits_auto_lock=*/false});
        return pump_tx(now, error, /*from_apply=*/true);
    }

    bool unlock_target(Clock::time_point now, std::string& error) override {
        const bool already_unlocking = std::any_of(
            tx_queue_.begin(), tx_queue_.end(),
            [](const QueuedFrame& item) { return item.frame.size() > 3 && item.frame[3] == aisheng_frame::kCancelLock; });
        if (already_unlocking) {
            return pump_tx(now, error, /*from_apply=*/true);
        }
        clear_pending();
        tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kAutoLockOff, 0, 0, now),
                                        /*enters_auto_lock=*/false, /*exits_auto_lock=*/true});
        tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kCancelLock, 0, 0, now),
                                        /*enters_auto_lock=*/false, /*exits_auto_lock=*/false});
        return pump_tx(now, error, /*from_apply=*/true);
    }

    bool set_detection(bool enabled, Clock::time_point now, std::string& error) override {
        clear_pending();
        if (!enabled && auto_lock_active_) {
            tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kAutoLockOff, 0, 0, now),
                                            /*enters_auto_lock=*/false, /*exits_auto_lock=*/true});
        }
        const auto command = enabled ? aisheng_frame::kDetectionOn : aisheng_frame::kDetectionOff;
        tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(command, 0, 0, now),
                                        /*enters_auto_lock=*/false, /*exits_auto_lock=*/false});
        return pump_tx(now, error, /*from_apply=*/true);
    }

    bool set_electric_lock(bool enabled, Clock::time_point now, std::string& error) override {
        if (enabled && auto_lock_active_) {
            clear_pending();
            tx_queue_.push_back(QueuedFrame{aisheng_frame::encode_at(aisheng_frame::kAutoLockOff, 0, 0, now),
                                            /*enters_auto_lock=*/false, /*exits_auto_lock=*/true});
            std::string exit_error;
            if (!pump_tx(now, exit_error, /*from_apply=*/true)) {
                error = std::move(exit_error);
                return false;
            }
        }
        error = "捷联 A2416A 不支持电锁控制";
        return false;
    }

    void clear_pending() {
        tx_queue_.clear();
        pending_tx_completed_ = false;
    }

    bool spacing_ready(Clock::time_point now) const {
        return !last_discrete_tx_ || now - *last_discrete_tx_ >= aisheng_frame::kJielianDiscreteSpacing;
    }

    bool pump_tx(Clock::time_point now, std::string& error, bool from_apply) {
        if (tx_queue_.empty() || !spacing_ready(now)) {
            return true;
        }
        const auto& head = tx_queue_.front();
        if (!send(head.frame, error)) {
            if (!from_apply) {
                SPDLOG_WARN("捷联待发控制帧发送失败，取消剩余发送：{}", error);
                record_deferred_error(error);
            }
            clear_pending();
            return false;
        }
        last_discrete_tx_ = now;
        if (head.frame.size() > 3 && head.frame[3] == aisheng_frame::kDetectionOff) {
            autonomous_detection_enabled_ = false;
        }
        if (head.enters_auto_lock) {
            auto_lock_active_ = true;
        }
        if (head.exits_auto_lock) {
            auto_lock_active_ = false;
        }
        tx_queue_.pop_front();
        if (tx_queue_.empty()) {
            pending_tx_completed_ = true;
        }
        return true;
    }

    void on_telemetry_lost() override {
        clear_pending();
        auto_lock_active_ = false;
        autonomous_detection_enabled_ = false;
    }

    void after_receive(Clock::time_point now) override {
        std::string error;
        pump_tx(now, error, /*from_apply=*/false);
    }

    FrameStreamParser stream_parser_{
        std::vector<std::uint8_t>(aisheng_frame::kTelemetryPrefix.begin(), aisheng_frame::kTelemetryPrefix.end()),
        aisheng_frame::kTelemetrySize, &aisheng_frame::valid};
    std::deque<QueuedFrame> tx_queue_;
    bool auto_lock_active_ = false;
    bool autonomous_detection_enabled_ = false;
    bool pending_tx_completed_ = false;
    std::optional<Clock::time_point> last_discrete_tx_;
};

class ZhongkeD80Driver final : public MovingPodDriver {
   public:
    ZhongkeD80Driver(std::unique_ptr<PodTransport> transport, std::optional<SessionKeepalive> keepalive,
                     PodMotionLimits limits, std::unique_ptr<PodFrameForwarder> forwarder)
        : MovingPodDriver(std::move(transport), std::move(keepalive), limits, std::move(forwarder)) {}

   private:
    void extract_frames(PodFrame& chunk, std::vector<PodFrame>& out) override {
        if (is_stream_transport()) {
            stream_parser_.feed(chunk, out);
        } else {
            out.push_back(std::move(chunk));
        }
    }

    void on_stream_reset() override { stream_parser_.clear(); }

    static void decode_fields(const PodFrame& frame, std::map<std::string, plane::common::PodStateField>& fields) {
        if (!zhongke_frame::valid(frame)) {
            return;
        }
        populate_gimbal_fields(read_i16(frame, 14) / 100.0, read_i16(frame, 12) / 100.0,
                               read_i16(frame, 24) / 100.0, read_i16(frame, 22) / 100.0, fields);
        const bool tracking = (frame[2] & 0x04) != 0;
        fields.emplace("跟踪有效", tracking);
        fields.emplace("目标自动提示", (frame[2] & 0x08) != 0);
        fields.emplace("电锁模式", (frame[3] & 0x02) != 0);
        fields.emplace("电机已使能", (frame[3] & 0x08) != 0);
        fields.emplace("变倍（×）", (frame[4] | ((frame[5] & 0x0F) << 8)) / 10.0);
        fields.emplace("状态字 1", std::int64_t{frame[2]});
        fields.emplace("状态字 2", std::int64_t{frame[3]});
        fields.emplace("状态字 3", std::int64_t{frame[5]});
        fields.emplace("自检完成", (frame[28] & 0x80) != 0);
        fields.emplace("控制故障", (frame[28] & 0x02) != 0);
        fields.emplace("成像故障", (frame[28] & 0x01) != 0);
        if (tracking) {
            fields.emplace("俯仰失调角（°）", read_i16(frame, 8) / 20.0);
            fields.emplace("偏航失调角（°）", read_i16(frame, 6) / 20.0);
        }
    }

    std::optional<PodTelemetry> decode_fast(const PodFrame& frame) override {
        if (!zhongke_frame::valid(frame)) {
            return std::nullopt;
        }
        PodTelemetry telemetry;
        set_measurement(telemetry, read_i16(frame, 14) / 100.0, read_i16(frame, 12) / 100.0,
                        read_i16(frame, 24) / 100.0, read_i16(frame, 22) / 100.0);
        telemetry.tracking_valid = (frame[2] & 0x04) != 0;
        if (telemetry.tracking_valid) {
            telemetry.pitch_misalignment_deg = read_i16(frame, 8) / 20.0;
            telemetry.yaw_misalignment_deg = read_i16(frame, 6) / 20.0;
        }
        telemetry.fields_decoder = &ZhongkeD80Driver::decode_fields;
        return telemetry;
    }

    bool set_rate(double yaw, double pitch, Clock::time_point, std::string& error) override {
        if (!exit_auto_lock(error)) {
            return false;
        }
        const double clamped_yaw =
            std::clamp(yaw, -zhongke_frame::kZhongkeMaxRateDegPerSec, zhongke_frame::kZhongkeMaxRateDegPerSec);
        const double clamped_pitch =
            std::clamp(pitch, -zhongke_frame::kZhongkeMaxRateDegPerSec, zhongke_frame::kZhongkeMaxRateDegPerSec);
        return send(zhongke_frame::encode(zhongke_frame::kSetRate, std::lround(clamped_yaw * 10.0),
                                          std::lround(clamped_pitch * 10.0)),
                    error);
    }

    bool set_angles(double yaw, double pitch, Clock::time_point, std::string& error,
                    bool exit_auto_lock_if_active) override {
        if (exit_auto_lock_if_active && !exit_auto_lock(error)) {
            return false;
        }
        return send(zhongke_frame::encode(zhongke_frame::kSetAngles, std::lround(yaw * 100.0),
                                          std::lround(pitch * 100.0)), error);
    }

    bool lock_target(long x, long y, Clock::time_point, std::string& error) override {
        if (!exit_auto_lock(error)) {
            return false;
        }
        return send(zhongke_frame::encode(zhongke_frame::kPointTrack, x - kStandardImageWidth / 2,
                                          y - kStandardImageHeight / 2),
                    error);
    }

    bool auto_lock_target(Clock::time_point, std::string& error) override {
        if (!send(zhongke_frame::encode(zhongke_frame::kDetectionOn), error)) {
            return false;
        }
        const bool sent = send(zhongke_frame::encode(zhongke_frame::kAutoTrack), error);
        if (sent) {
            auto_lock_active_ = true;
        }
        return sent;
    }

    bool unlock_target(Clock::time_point, std::string& error) override {
        const bool sent = send(zhongke_frame::encode(zhongke_frame::kStopTrack), error);
        if (sent) {
            auto_lock_active_ = false;
        }
        return sent;
    }

    bool set_detection(bool enabled, Clock::time_point, std::string& error) override {
        if (!enabled && !exit_auto_lock(error)) {
            return false;
        }
        return send(zhongke_frame::encode(enabled ? zhongke_frame::kDetectionOn : zhongke_frame::kDetectionOff),
                    error);
    }

    bool set_electric_lock(bool enabled, Clock::time_point, std::string& error) override {
        if (enabled && !exit_auto_lock(error)) {
            return false;
        }
        return send(
            zhongke_frame::encode(enabled ? zhongke_frame::kElectricLockOn : zhongke_frame::kElectricLockOff), error);
    }

    bool exit_auto_lock(std::string& error) {
        if (!auto_lock_active_) {
            return true;
        }
        if (!send(zhongke_frame::encode(zhongke_frame::kStopTrack), error)) {
            return false;
        }
        auto_lock_active_ = false;
        return true;
    }

    void on_telemetry_lost() override { auto_lock_active_ = false; }

    FrameStreamParser stream_parser_{
        std::vector<std::uint8_t>(zhongke_frame::kTelemetryPrefix.begin(), zhongke_frame::kTelemetryPrefix.end()),
        zhongke_frame::kTelemetrySize, &zhongke_frame::valid};
    bool auto_lock_active_ = false;
};

}  // namespace

bool validate_pod_motion_limits(const PodMotionLimits& limits, std::string& error) {
    if (!std::isfinite(limits.min_yaw_deg) || !std::isfinite(limits.max_yaw_deg) ||
        limits.max_yaw_deg <= limits.min_yaw_deg) {
        error = "云台方位角限位非法，须满足 az_min_deg < az_max_deg";
        return false;
    }
    if (limits.min_yaw_deg < -180.0 || limits.max_yaw_deg > 180.0) {
        error = "云台方位角限位须在 [-180, 180] 度内";
        return false;
    }
    if (!std::isfinite(limits.min_pitch_deg) || !std::isfinite(limits.max_pitch_deg) ||
        limits.max_pitch_deg <= limits.min_pitch_deg) {
        error = "云台俯仰角限位非法，须满足 el_min_deg < el_max_deg";
        return false;
    }
    if (limits.min_pitch_deg < -90.0 || limits.max_pitch_deg > 90.0) {
        error = "云台俯仰角限位须在 [-90, 90] 度内";
        return false;
    }
    constexpr double kMaxValidPodRateDegPerSec = 3600.0;
    if (!std::isfinite(limits.max_yaw_rate_deg_s) || limits.max_yaw_rate_deg_s <= 0.0 ||
        limits.max_yaw_rate_deg_s > kMaxValidPodRateDegPerSec || !std::isfinite(limits.max_pitch_rate_deg_s) ||
        limits.max_pitch_rate_deg_s <= 0.0 || limits.max_pitch_rate_deg_s > kMaxValidPodRateDegPerSec) {
        error = "云台最大角速度必须为 (0, 3600] 范围内的有限正数";
        return false;
    }
    error.clear();
    return true;
}

bool load_pod_motion_limits_from_ini(const std::string& ini_path, PodMotionLimits& out, std::string& error) {
    error.clear();
    std::ifstream file(ini_path);
    if (!file.is_open()) {
        error = "无法打开导引头参数文件: " + ini_path;
        return false;
    }

    bool found_section = false;
    bool in_section = false;
    std::unordered_set<std::string> seen;
    PodMotionLimits parsed;
    std::string line;
    int line_number = 0;

    const auto fail = [&](int current_line, const std::string& message) {
        error = ini_path + ":" + std::to_string(current_line) + ": " + message;
        return false;
    };

    while (std::getline(file, line)) {
        ++line_number;
        if (line_number == 1 && line.size() >= 3 && static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB && static_cast<unsigned char>(line[2]) == 0xBF) {
            line.erase(0, 3);
        }
        line = trim_ini(line);
        if (line.empty() || line.front() == '#' || line.front() == ';') {
            continue;
        }
        if (line.front() == '[') {
            const auto close = line.find(']');
            if (close == std::string::npos) {
                return fail(line_number, "配置节缺少 ']'");
            }
            const std::string trailing = trim_ini(line.substr(close + 1));
            if (!trailing.empty() && trailing.front() != '#' && trailing.front() != ';') {
                return fail(line_number, "配置节格式无效");
            }
            const std::string section = trim_ini(line.substr(1, close - 1));
            in_section = (section == "seeker");
            found_section = found_section || in_section;
            continue;
        }
        if (!in_section) {
            continue;
        }
        const auto separator = line.find('=');
        if (separator == std::string::npos) {
            return fail(line_number, "缺少 '='");
        }
        const std::string key = trim_ini(line.substr(0, separator));
        const std::string value = trim_ini(strip_ini_comment(line.substr(separator + 1)));
        if (key.empty()) {
            return fail(line_number, "配置键为空");
        }
        if (value.empty()) {
            return fail(line_number, "配置键 '" + key + "' 的值为空");
        }
        if (!seen.insert(key).second) {
            return fail(line_number, "重复配置键 '" + key + "'");
        }
        double number = 0.0;
        if (key == "az_min_deg") {
            if (!parse_ini_double(value, number)) return fail(line_number, "az_min_deg 不是有效数字");
            parsed.min_yaw_deg = number;
        } else if (key == "az_max_deg") {
            if (!parse_ini_double(value, number)) return fail(line_number, "az_max_deg 不是有效数字");
            parsed.max_yaw_deg = number;
        } else if (key == "el_min_deg") {
            if (!parse_ini_double(value, number)) return fail(line_number, "el_min_deg 不是有效数字");
            parsed.min_pitch_deg = number;
        } else if (key == "el_max_deg") {
            if (!parse_ini_double(value, number)) return fail(line_number, "el_max_deg 不是有效数字");
            parsed.max_pitch_deg = number;
        } else if (key == "az_rate_max_deg_s") {
            if (!parse_ini_double(value, number)) return fail(line_number, "az_rate_max_deg_s 不是有效数字");
            parsed.max_yaw_rate_deg_s = number;
        } else if (key == "el_rate_max_deg_s") {
            if (!parse_ini_double(value, number)) return fail(line_number, "el_rate_max_deg_s 不是有效数字");
            parsed.max_pitch_rate_deg_s = number;
        }
    }
    if (file.bad()) {
        error = "读取导引头参数文件失败: " + ini_path;
        return false;
    }
    if (!found_section) {
        error = ini_path + ": 缺少 [seeker] 章节";
        return false;
    }
    static constexpr std::array<const char*, 6> kRequiredKeys{
        "az_min_deg", "az_max_deg", "el_min_deg", "el_max_deg", "az_rate_max_deg_s", "el_rate_max_deg_s",
    };
    for (const char* required : kRequiredKeys) {
        if (seen.count(required) == 0) {
            error = ini_path + ": 缺少导引头配置项 '" + std::string(required) + "'";
            return false;
        }
    }
    std::string validation_error;
    if (!validate_pod_motion_limits(parsed, validation_error)) {
        error = ini_path + ": " + validation_error;
        return false;
    }
    out = parsed;
    return true;
}

std::unique_ptr<PodDriver> make_pod_driver(std::string_view model, std::unique_ptr<PodTransport> transport,
                                          std::string& error, std::unique_ptr<PodFrameForwarder> forwarder,
                                          std::optional<PodMotionLimits> motion_limits) {
    if (!transport) {
        error = "吊舱驱动缺少有效传输";
        return nullptr;
    }
    const bool is_aisheng_gimbal =
        model == plane::common::kSeekerModelAishengD75 || model == plane::common::kSeekerModelAishengD65;
    if (is_aisheng_gimbal || model == plane::common::kSeekerModelZhongkeD80) {
        if (!motion_limits) {
            error = "两轴吊舱驱动缺少导引头机械限位配置";
            return nullptr;
        }
        if (!validate_pod_motion_limits(*motion_limits, error)) {
            return nullptr;
        }
        if (is_aisheng_gimbal) {
            return std::make_unique<AishengGimbalDriver>(std::move(transport), std::nullopt, *motion_limits,
                                                         std::move(forwarder));
        }
        return std::make_unique<ZhongkeD80Driver>(std::move(transport),
                                                 SessionKeepalive{zhongke_frame::encode(0), 200ms}, *motion_limits,
                                                 std::move(forwarder));
    }
    if (model == plane::common::kSeekerModelJielianA2416a) {
        return std::make_unique<JielianA2416aDriver>(std::move(transport), std::nullopt, std::move(forwarder));
    }
    error = "未接入的 pod_model：" + std::string(model);
    return nullptr;
}

}  // namespace plane::camera

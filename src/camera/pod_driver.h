#pragma once

#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

#include "camera/pod_transport.h"
#include "model/message.h"

namespace plane::camera {

class PodFrameForwarder;

struct PodGimbalTelemetry {
    double yaw_deg = 0.0;
    double pitch_deg = 0.0;
    double yaw_rate_deg_s = 0.0;
    double pitch_rate_deg_s = 0.0;
    /// NED 惯性视线方位角变化率（°/s，艾晟 104B 字节 24..25，右转为正）。
    std::optional<double> los_yaw_rate_deg_s;
    /// NED 惯性视线俯仰角变化率（°/s，艾晟 104B 字节 22..23，抬升为正）。
    std::optional<double> los_pitch_rate_deg_s;
};

using PodFieldsDecoder = void (*)(const PodFrame& frame,
                                  std::map<std::string, plane::common::PodStateField>& fields);

struct PodTelemetry {
    std::map<std::string, plane::common::PodStateField> fields;
    PodFrame raw_frame;
    PodFieldsDecoder fields_decoder = nullptr;
    std::optional<bool> auto_lock_enabled;
    /// 协议自主识别/目标检测开启状态（艾晟/捷联 104B 帧 frame[27] == 1；不支持的型号为 nullopt）。
    std::optional<bool> autonomous_detection_enabled;
    bool tracking_valid = false;
    double yaw_misalignment_deg = 0.0;
    double pitch_misalignment_deg = 0.0;
    std::optional<PodGimbalTelemetry> gimbal;
};

/// 两轴吊舱机械角度与角速度限位（单位：° 与 °/s），来自导引头 INI 的 [seeker] 节。
struct PodMotionLimits {
    double min_yaw_deg = 0.0;
    double max_yaw_deg = 0.0;
    double min_pitch_deg = 0.0;
    double max_pitch_deg = 0.0;
    double max_yaw_rate_deg_s = 0.0;
    double max_pitch_rate_deg_s = 0.0;
};

/// 校验两轴吊舱机械限位与最大角速度是否有效；无效时通过 error 返回中文原因。
bool validate_pod_motion_limits(const PodMotionLimits& limits, std::string& error);

/// 从导引头 INI 的 [seeker] 节读取两轴机械限位与最大角速度。
bool load_pod_motion_limits_from_ini(const std::string& ini_path, PodMotionLimits& out, std::string& error);

/// 单个型号的吊舱驱动，由相机工作线程串行调用。
class PodDriver {
   public:
    virtual ~PodDriver() = default;

    virtual plane::common::SeekerType seeker_type() const = 0;
    virtual bool can_move() const { return seeker_type() == plane::common::SeekerType::TwoAxisGimbal; }
    virtual bool start(std::string& error) = 0;
    /// 处理输入帧和周期协议操作，只在收到新有效帧时返回测量。
    virtual std::optional<PodTelemetry> tick(std::chrono::steady_clock::time_point now) = 0;
    /// 快速遥测节拍：include_fields 为 false 时跳过构建中文状态字典，仅填充轻量控制测量与原始帧延迟解码器。
    virtual std::optional<PodTelemetry> tick(std::chrono::steady_clock::time_point now, bool /*include_fields*/) {
        return tick(now);
    }
    /// 返回是否提交给驱动。设备实际执行情况由遥测确认。
    virtual bool apply(const plane::common::PodCommand& command, std::chrono::steady_clock::time_point now,
                       std::string& error) = 0;
    /// 应用任务中制导生成的两轴绝对角度；与自动锁定并行，不退出已启用的自动锁定模式。
    virtual bool apply_task_angles(double yaw_deg, double pitch_deg, std::chrono::steady_clock::time_point now,
                                   std::string& error) {
        plane::common::PodCommand command;
        command.type = plane::common::PodCommandType::SetAngles;
        command.yaw_deg = yaw_deg;
        command.pitch_deg = pitch_deg;
        return apply(command, now, error);
    }
    /// 是否仍有待按节拍发送的离散控制帧（用于正常退出前短暂排空与防重复重试）。
    virtual bool has_pending_commands() const { return false; }
    /// 消费“待发离散队列刚通过实际发送完成排空”边沿（超时丢弃、发送失败或清队取消返回 false）。
    virtual bool consume_pending_tx_completed() { return false; }
    /// 消费延迟发送阶段（如 tick/pump_tx）产生的最新错误消息；无错误返回空串。
    virtual std::string consume_deferred_error() { return {}; }
    /// 注册收到新遥测数据时的异步唤醒回调（转发至底层传输层）。
    virtual void set_rx_notify(std::function<void()> /*callback*/) {}
    virtual void stop() = 0;
};

std::unique_ptr<PodDriver> make_pod_driver(std::string_view model, std::unique_ptr<PodTransport> transport,
                                          std::string& error,
                                          std::unique_ptr<PodFrameForwarder> forwarder = nullptr,
                                          std::optional<PodMotionLimits> motion_limits = std::nullopt);

}  // namespace plane::camera

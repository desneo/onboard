#pragma once

#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

#include "camera/pod_transport.h"
#include "message.h"

namespace plane::camera {

class PodFrameForwarder;

struct PodGimbalTelemetry {
    double yaw_deg = 0.0;
    double pitch_deg = 0.0;
    double yaw_rate_deg_s = 0.0;
    double pitch_rate_deg_s = 0.0;
};

struct PodOpticalTrackingTelemetry {
    double yaw_misalignment_deg = 0.0;
    double pitch_misalignment_deg = 0.0;
    double yaw_los_rate_deg_s = 0.0;
    double pitch_los_rate_deg_s = 0.0;
    bool los_rate_valid = false;
};

using PodFieldsDecoder = void (*)(const PodFrame& frame,
                                  std::map<std::string, plane::model::PodStateField>& fields);

struct PodTelemetry {
    std::map<std::string, plane::model::PodStateField> fields;
    PodFrame raw_frame;
    PodFieldsDecoder fields_decoder = nullptr;
    std::optional<bool> auto_lock_enabled;
    bool tracking_valid = false;
    std::optional<PodGimbalTelemetry> gimbal;
    std::optional<PodOpticalTrackingTelemetry> optical;
};

/// 单个型号的吊舱驱动，由相机工作线程串行调用。
class PodDriver {
   public:
    virtual ~PodDriver() = default;

    virtual bool can_move() const = 0;
    virtual bool start(std::string& error) = 0;
    /// 处理输入帧和周期协议操作，只在收到新有效帧时返回测量。
    virtual std::optional<PodTelemetry> tick(std::chrono::steady_clock::time_point now) = 0;
    /// 快速遥测节拍：include_fields 为 false 时跳过构建中文状态字典，仅填充轻量控制测量与原始帧延迟解码器。
    virtual std::optional<PodTelemetry> tick(std::chrono::steady_clock::time_point now, bool /*include_fields*/) {
        return tick(now);
    }
    /// 返回是否提交给驱动。设备实际执行情况由遥测确认。
    virtual bool apply(const plane::model::PodCommand& command, std::chrono::steady_clock::time_point now,
                       std::string& error) = 0;
    /// 应用任务中制导生成的两轴绝对角度；与自动锁定并行，不退出已启用的自动锁定模式。
    virtual bool apply_task_angles(double yaw_deg, double pitch_deg, std::chrono::steady_clock::time_point now,
                                   std::string& error) {
        plane::model::PodCommand command;
        command.type = plane::model::PodCommandType::SetAngles;
        command.yaw_deg = yaw_deg;
        command.pitch_deg = pitch_deg;
        return apply(command, now, error);
    }
    /// 是否仍有待按节拍发送的离散控制帧（用于正常退出前短暂排空）。
    virtual bool has_pending_commands() const { return false; }
    /// 注册收到新遥测数据时的异步唤醒回调（转发至底层传输层）。
    virtual void set_rx_notify(std::function<void()> /*callback*/) {}
    virtual void stop() = 0;
};

std::unique_ptr<PodDriver> make_pod_driver(std::string_view model, std::unique_ptr<PodTransport> transport,
                                          std::string& error,
                                          std::unique_ptr<PodFrameForwarder> forwarder = nullptr);

}  // namespace plane::camera

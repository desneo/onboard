#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>

#include "message.h"

namespace plane::camera {

/// 吊舱两轴实测状态。Camera Control 对外统一使用度，算法适配层负责转换为弧度。
struct PodGimbalState {
    double yaw_deg = 0.0;
    double pitch_deg = 0.0;
    double yaw_rate_deg_s = 0.0;
    double pitch_rate_deg_s = 0.0;
    std::int64_t timestamp_ms = 0;
};

/// AntiUav 中制导生成的两轴绝对角度。Camera Control 转换为设备 SetAngles 指令。
struct TaskGimbalAngles {
    double yaw_deg = 0.0;
    double pitch_deg = 0.0;
};

/// 只读光学导引头测量快照（弧度制，receive_time_s 为本机 CLOCK_MONOTONIC 秒，供高频闭环算法消费）。
struct PodOpticalMeasurement {
    bool valid = false;
    bool connected = false;
    bool tracking = false;
    bool can_move = false;
    std::uint32_t sequence = 0;
    double receive_time_s = 0.0;
    double frame_yaw_rad = 0.0;
    double frame_pitch_rad = 0.0;
    double frame_yaw_rate_rad_s = 0.0;
    double frame_pitch_rate_rad_s = 0.0;
    bool frame_rate_valid = false;
    double yaw_misalignment_rad = 0.0;
    double pitch_misalignment_rad = 0.0;
    double yaw_los_rate_rad_s = 0.0;
    double pitch_los_rate_rad_s = 0.0;
    bool los_rate_valid = false;
};

using PodOpticalMeasurementCallback = std::function<void(const PodOpticalMeasurement&)>;

class CameraControlApi {
   public:
    virtual ~CameraControlApi() = default;

    /// 接收北向指令，吊舱 I/O 由 Camera 工作线程执行。
    virtual void submit_command(const model::PodCommand& command,
                                std::chrono::steady_clock::time_point received_at) = 0;
    /// 设置 AntiUav 任务所需的自动锁定状态；相机模块负责重试和遥测确认。
    virtual void set_task_auto_lock_enabled(bool enabled) = 0;
    virtual std::optional<model::PodState> pod_state() const = 0;
    virtual std::optional<PodGimbalState> gimbal_state() const { return std::nullopt; }
    /// 当前是否存在有效吊舱遥测且导引头处于有效跟踪状态（跟踪有效=true）。
    virtual bool tracking_valid() const { return false; }
    /// 当前配置的导引头是否支持机械转向。
    virtual bool can_move() const {
        const auto state = pod_state();
        return state && state->canMove;
    }
    /// 获取最新只读光学导引头测量快照（不改变外部 PodState 协议与任务控制行为）。
    virtual std::optional<PodOpticalMeasurement> latest_optical_measurement() const { return std::nullopt; }
    /// 注册收到新有效导引头遥测帧时的只读回调（在相机工作线程触发，空回调取消注册）。
    virtual void set_optical_measurement_callback(PodOpticalMeasurementCallback) {}

    /// 开始一轮任务云台控制；新会话会清除上一轮人工接管状态。
    virtual void begin_task_gimbal_control() {}
    /// 更新任务期望角度；nullopt 表示 Hold，只清除尚未执行的角度。
    /// 返回 false 表示本轮任务已被人工机械指令接管。
    virtual bool set_task_gimbal_angles(std::optional<TaskGimbalAngles>) { return true; }
    virtual void end_task_gimbal_control() {}
};

}  // namespace plane::camera

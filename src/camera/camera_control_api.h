#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

#include "model/message.h"

namespace plane::camera {

/// 吊舱两轴实测状态。Camera Control 对外统一使用度，算法适配层负责转换为弧度。
struct PodGimbalState {
    double yaw_deg = 0.0;
    double pitch_deg = 0.0;
    double yaw_rate_deg_s = 0.0;
    double pitch_rate_deg_s = 0.0;
    std::int64_t timestamp_ms = 0;
    /// NED 惯性视线方位角变化率（°/s，艾晟 D65/D75 协议字节 24..25，右转为正）。
    std::optional<double> los_yaw_rate_deg_s;
    /// NED 惯性视线俯仰角变化率（°/s，艾晟 D65/D75 协议字节 22..23，抬升为正）。
    std::optional<double> los_pitch_rate_deg_s;
};

/// AntiUav 制导生成的两轴绝对角度。Camera Control 转换为设备 SetAngles 指令。
struct TaskGimbalAngles {
    double yaw_deg = 0.0;
    double pitch_deg = 0.0;
};

/// 导引头轻量光学量测快照（度制，右正上正），供端到端制导低延迟消费。
struct PodOpticalState {
    bool connected = false;
    bool tracking_valid = false;
    double yaw_misalignment_deg = 0.0;
    double pitch_misalignment_deg = 0.0;
    std::optional<PodGimbalState> gimbal;
    double sample_monotonic_s = 0.0;   ///< 仅在收到新有效导引头帧时更新（CLOCK_MONOTONIC 秒）
    std::uint32_t frame_sequence = 0;  ///< 仅在收到新有效导引头帧时递增
};

class CameraControlApi {
   public:
    virtual ~CameraControlApi() = default;

    /// 接收北向指令，吊舱 I/O 由 Camera 工作线程执行。
    virtual void submit_command(const common::PodCommand& command,
                                std::chrono::steady_clock::time_point received_at) = 0;
    /// 设置 AntiUav 任务所需的自动锁定状态；相机模块负责重试和遥测确认。
    virtual void set_task_auto_lock_enabled(bool enabled) = 0;
    virtual std::optional<common::PodState> pod_state() const = 0;
    virtual std::optional<PodGimbalState> gimbal_state() const { return std::nullopt; }
    /// 读取最新导引头光学跟踪与失调角轻量快照（含单调收帧时刻与递增帧序号）。
    virtual PodOpticalState optical_state() const { return {}; }
    /// 当前是否存在有效吊舱遥测且导引头处于有效跟踪状态（跟踪有效=true）。
    virtual bool tracking_valid() const { return false; }

    /// 开始一轮任务云台控制；新会话会清除上一轮人工接管状态。
    virtual void begin_task_gimbal_control() {}
    /// 更新任务期望角度；nullopt 表示 Hold，只清除尚未执行的角度。
    /// 返回 false 表示本轮任务已被人工机械指令接管。
    virtual bool set_task_gimbal_angles(std::optional<TaskGimbalAngles>) { return true; }
    virtual void end_task_gimbal_control() {}
};

}  // namespace plane::camera

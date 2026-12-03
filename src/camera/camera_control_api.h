#pragma once

#include <chrono>
#include <optional>

#include "message.h"

namespace plane::camera {

class CameraControlApi {
   public:
    virtual ~CameraControlApi() = default;

    /// 接收北向指令，吊舱 I/O 由 Camera 工作线程执行。
    virtual void submit_command(const model::PodCommand& command,
                                std::chrono::steady_clock::time_point received_at) = 0;
    /// 设置 AntiUav 任务所需的自动锁定状态；相机模块负责重试和遥测确认。
    virtual void set_task_auto_lock_enabled(bool enabled) = 0;
    virtual std::optional<model::PodState> pod_state() const = 0;
};

}  // namespace plane::camera

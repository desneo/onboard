#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <string>
#include <thread>

#include "camera/camera_control_api.h"
#include "camera/pod_driver.h"
#include "core/config.h"
#include "core/module.h"

namespace plane::camera {

class CameraControlModule final : public plane::core::IModule, public CameraControlApi {
   public:
    explicit CameraControlModule(const core::AppConfig& config);
    CameraControlModule(const core::AppConfig& config, std::unique_ptr<PodDriver> driver);
    ~CameraControlModule() override;

    std::string name() const override;
    bool init() override;
    bool start() override;
    void stop() override;
    void release() override;

    void submit_command(const common::PodCommand& command, std::chrono::steady_clock::time_point received_at) override;
    void set_task_auto_lock_enabled(bool enabled) override;
    std::optional<common::PodState> pod_state() const override;
    std::optional<PodGimbalState> gimbal_state() const override;
    PodOpticalState optical_state() const override;
    bool tracking_valid() const override;
    void begin_task_gimbal_control() override;
    bool set_task_gimbal_angles(std::optional<TaskGimbalAngles> angles) override;
    void end_task_gimbal_control() override;

   private:
    struct ReceivedCommand {
        common::PodCommand command;
        std::chrono::steady_clock::time_point received_at;
        bool task_gimbal = false;
        std::uint64_t task_gimbal_generation = 0;
    };

    void worker_loop();
    void ensure_state_initialized();
    void set_control_error(std::string error);

    const core::AppConfig& config_;
    std::mutex lifecycle_mutex_;
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    bool rx_ready_ = false;
    mutable std::shared_mutex state_mutex_;
    std::optional<common::PodState> state_;
    PodFrame latest_raw_frame_;
    PodFieldsDecoder fields_decoder_ = nullptr;
    std::optional<PodGimbalState> gimbal_state_;
    PodOpticalState optical_state_;
    bool tracking_valid_ = false;
    std::string control_error_;
    std::deque<ReceivedCommand> commands_;
    bool task_gimbal_active_ = false;
    bool task_gimbal_manual_override_ = false;
    std::uint64_t task_gimbal_generation_ = 0;
    std::optional<bool> task_auto_lock_desired_;
    std::uint64_t task_auto_lock_generation_ = 0;
    bool running_ = false;
    std::unique_ptr<PodDriver> driver_;
    std::thread worker_;
};

}  // namespace plane::camera

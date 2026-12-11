#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "camera/camera_control_api.h"
#include "core/config.h"
#include "flight_control/flight_control_api.h"
#include "state/state_store_api.h"
#include "target/target_store_api.h"

namespace plane::task {

/// 端到端反无制导控制器：封装 libe2e_alg.so 生命周期、60 Hz 独立控制循环、
/// 水平距离自动跟踪触发、双轴预锁凝视交权与最长运行超时保护。
class E2eController {
   public:
    enum class Status { Running, Failure };

    E2eController(const plane::core::AppConfig& config, plane::flight_control::FlightControlApi& flight_control,
                  plane::state::StateStoreApi& state_store, plane::target::TargetStoreApi& target_store,
                  plane::camera::CameraControlApi& camera_control);
    ~E2eController();

    bool begin(const std::string& target_track_id, std::uint64_t target_revision, std::string& error);
    Status poll(std::string& error);
    void stop();

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace plane::task

#pragma once

#include <memory>
#include <string>

#include "camera/camera_control_api.h"
#include "core/config.h"
#include "core/event_bus.h"
#include "flight_control/flight_control_api.h"
#include "state/state_store_api.h"
#include "target/target_store_api.h"

namespace plane::task {

/// 端到端 V17.3c 闭环控制器：托管独立 60 Hz 单调时钟控制线程、高频姿态转发、水平距离自动跟踪、预锁凝视交权与异步黑匣子。
class E2eController {
   public:
    enum class TickResult { Running, Completed, Failure };

    E2eController(plane::core::EventBus& event_bus, const plane::core::AppConfig& config,
                  plane::flight_control::FlightControlApi& flight_control,
                  plane::state::StateStoreApi& state_store, plane::target::TargetStoreApi& target_store,
                  plane::camera::CameraControlApi* camera_control = nullptr);
    ~E2eController();

    void start();
    bool begin(const std::string& requested_track_id, std::string& error);
    TickResult tick(std::string& error);
    void stop();

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace plane::task

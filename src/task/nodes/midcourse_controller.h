#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "camera/camera_control_api.h"
#include "core/config.h"
#include "core/event_bus.h"
#include "flight_control/flight_control_api.h"
#include "model/message.h"
#include "state/state_store_api.h"
#include "target/target_store_api.h"

namespace plane::task {

/// 中制导会话：管理聚合算法门面及雷达更新与行为树 tick 的并发。
class MidcourseController {
   public:
    enum class TickResult { Running, Handover, Failure };

    MidcourseController(plane::core::EventBus& event_bus, const plane::core::AppConfig& config,
                        plane::flight_control::FlightControlApi& flight_control,
                        plane::state::StateStoreApi& state_store, plane::target::TargetStoreApi& target_store,
                        plane::camera::CameraControlApi& camera_control);
    ~MidcourseController();

    void start();
    bool begin(const std::string& requested_track_id, std::uint64_t target_history_start_revision,
               std::string& error);
    TickResult tick(std::string& error);
    void stop();
    std::optional<plane::common::MidcourseState> latest_state() const;

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace plane::task

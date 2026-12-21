#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "algorithm/terminal_alg.h"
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

    /// 中制导转机载 E2E 末制导时的后台预热与交班回调（仅 MidcourseE2e 模式使用）。
    struct E2eHandoverHooks {
        std::function<bool(const std::string& locked_track_id, std::uint64_t target_revision, std::string& error)>
            begin_prewarm;
        std::function<bool(std::string& error)> poll_healthy;
        std::function<bool(std::int64_t* elapsed_ms_out)> prewarm_ready;
        std::function<void(bool auto_lock_requested)> handoff_auto_lock;
        std::function<void()> stop_prewarm;
    };

    /// 中制导转机载传统末制导时的后台就绪监测与交班回调（仅 MidcourseOnboardTerminal 模式使用）。
    struct OnboardTerminalHooks {
        std::function<bool(std::string& error)> begin_standby;
        std::function<bool(std::string& error)> poll_healthy;
        std::function<plane::algorithm::TerminalStatus()> latest_status;
        std::function<void()> stop_standby;
    };

    MidcourseController(plane::core::EventBus& event_bus, const plane::core::AppConfig& config,
                        plane::flight_control::FlightControlApi& flight_control,
                        plane::state::StateStoreApi& state_store, plane::target::TargetStoreApi& target_store,
                        plane::camera::CameraControlApi& camera_control, E2eHandoverHooks e2e_hooks = {},
                        OnboardTerminalHooks terminal_hooks = {});
    ~MidcourseController();

    void start();
    void shutdown();
    bool begin(const std::string& requested_track_id, std::uint64_t target_history_start_revision, std::string& error,
               std::optional<plane::core::MidcourseHandoverSignal> handover_signal_override = std::nullopt,
               int attack_attempt = 1, const std::string& task_id = {});
    TickResult tick(std::string& error);
    void stop();
    std::optional<plane::common::MidcourseState> latest_state() const;

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace plane::task

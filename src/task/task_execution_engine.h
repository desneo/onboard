#pragma once

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/control_node.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "camera/camera_control_api.h"
#include "core/config.h"
#include "core/event_bus.h"
#include "core/module.h"
#include "core/system_param_api.h"
#include "flight_control/flight_control_api.h"
#include "state/state_store_api.h"
#include "task/command_context.h"
#include "task/geofence.h"
#include "task/midcourse_state_provider.h"
#include "task/nodes/e2e_controller.h"
#include "task/nodes/midcourse_controller.h"
#include "task/nodes/onboard_terminal_controller.h"
#include "task/suicide_task_context.h"
#include "task/task_execution_engine_api.h"
#include "target/target_store_api.h"

namespace plane::task {

/// 任务执行引擎：taskCode → 内置 BehaviorTree，tick 执行并上报进度/结果（ARCHITECTURE §9）。
class TaskExecutionEngine final : public plane::core::IModule,
                                  public TaskExecutionEngineApi,
                                  public MidcourseStateProvider {
   public:
    TaskExecutionEngine(plane::core::EventBus& event_bus, const plane::core::AppConfig& config,
                        plane::flight_control::FlightControlApi& flight_control,
                        plane::state::StateStoreApi& state_store, plane::core::SystemParamApi& system_param,
                        plane::target::TargetStoreApi& target_store,
                        plane::camera::CameraControlApi& camera_control);
    ~TaskExecutionEngine() override;

    std::string name() const override;
    bool init() override;
    bool start() override;
    void stop() override;
    void release() override;

    bool allow_task_start(const plane::common::TaskInfo& task, std::string& reason) const override;
    bool allow_command_start(const plane::common::Command& command, std::string& reason) const override;
    std::optional<std::uint64_t> snapshot_target_revision() const override;
    bool start(std::uint64_t execution_id, const plane::common::TaskInfo& task, std::string& error) override;
    bool start_with_target_revision(std::uint64_t execution_id, const plane::common::TaskInfo& task,
                                    std::optional<std::uint64_t> queued_target_revision,
                                    std::string& error) override;
    bool start_command(std::uint64_t execution_id, const plane::common::Command& command,
                       std::string& error) override;
    bool abort(bool acknowledge_takeover = false) override;
    bool abort_with_mode(AbortMode mode) override;
    void cancel_cleanup() override;
    bool control_can_advance() const override;
    std::optional<plane::common::MidcourseState> midcourse_state() const override;

   private:
    struct ExecutionSnapshot {
        std::uint64_t execution_id = 0;
        bool is_task_tree = false;
        bool is_self_check = false;
        bool is_emergency_command = false;
        plane::core::AntiUavGuidanceMode guidance_mode = plane::core::AntiUavGuidanceMode::MidcoursePx4Terminal;
        std::string tree_name;
        std::string current_node;
    };

    BT::Tree build_command_tree(const std::vector<std::string>& node_names);
    BT::Tree build_task_tree(const std::vector<std::string>& node_names);
    /// 在持有 lifecycle_mutex_ 与 mutex_ 的状态下装载并启动一棵树（供任务/指令共用）。
    void launch_tree_locked(std::uint64_t execution_id, BT::Tree tree, const std::string& tree_name,
                            const std::string& tree_structure);
    void tick_loop();
    void publish_progress(const ExecutionSnapshot& snapshot, const std::string& node);
    void finish(const ExecutionSnapshot& snapshot, plane::common::TaskStatus status, const std::string& detail,
                bool geofence_triggered = false);
    bool is_self_check_tree_locked() const;
    bool is_emergency_command_tree_locked() const;
    bool stop_control_locked(AbortMode mode, bool restore_self_check);
    void halt_tree_locked(bool restore_self_check = false);
    void cleanup_control_for(bool is_task_tree, plane::core::AntiUavGuidanceMode guidance_mode,
                             const std::string& last_node, bool hold_non_offboard_in_air = false,
                             bool emergency = false);
    bool stop_px4_terminal_and_wait(bool abort_on_interruption, bool px4_terminal_may_be_active, std::string& error);
    bool prepare_reattack_to_following(std::string& error);
    void cancel_target_requirement();
    void restore_target_requirement(const std::string& track_id);

    plane::core::EventBus& event_bus_;
    const plane::core::AppConfig& config_;
    plane::flight_control::FlightControlApi& flight_control_;
    plane::state::StateStoreApi& state_store_;
    plane::core::SystemParamApi& system_param_;
    plane::target::TargetStoreApi& target_store_;
    plane::camera::CameraControlApi& camera_control_;
    E2eController e2e_controller_;
    OnboardTerminalController onboard_terminal_controller_;
    MidcourseController midcourse_controller_;
    Geofence geofence_;

    // lifecycle_mutex_ 仅串行化 start/start_command/abort/stop，tick_loop 绝不获取该锁。
    std::mutex lifecycle_mutex_;
    std::mutex mutex_;
    std::uint64_t execution_id_ = 0;
    bool tree_ready_ = false;
    bool control_cleaned_ = true;
    bool is_task_tree_ = false;  ///< 当前树是否为任务树
    plane::core::AntiUavGuidanceMode active_guidance_mode_ =
        plane::core::AntiUavGuidanceMode::MidcoursePx4Terminal;  ///< 当前反无任务树生效的制导分支
    std::string current_node_;
    std::string last_active_node_;
    std::string current_tree_name_;
    // 上下文与 ticking_ 声明在 tree_ 之前，保证节点析构时仍有效。
    CommandContext command_context_;
    SuicideTaskContext task_context_;
    std::atomic<bool> ticking_{false};
    std::atomic<bool> target_requirement_active_{false};
    std::atomic<std::uint64_t> active_execution_id_{0};
    std::atomic<bool> cleanup_aborted_{false};
    std::mutex cleanup_wait_mutex_;
    std::condition_variable cleanup_wait_cv_;
    BT::Tree tree_;
    std::thread tick_thread_;
};

}  // namespace plane::task

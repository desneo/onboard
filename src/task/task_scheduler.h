#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <variant>
#include <vector>

#include "communication/communication_api.h"
#include "core/config.h"
#include "core/event_bus.h"
#include "core/module.h"
#include "flight_control/flight_control_events.h"
#include "task/task_events.h"
#include "task/task_execution_engine_api.h"
#include "task/task_state_provider.h"

namespace plane::task {

/// Task Scheduler：Task 与独立 Command 的唯一控制仲裁者（ARCHITECTURE §3.1/§6）。
/// EventBus 回调微秒级入队，由内部 dispatch_worker_ 线程串行执行慢清理与派发，避免阻塞通信主线程。
class TaskScheduler final : public plane::core::IModule, public TaskStateProvider {
   public:
    TaskScheduler(plane::core::EventBus& event_bus, const plane::core::AppConfig& config,
                  TaskExecutionEngineApi* engine = nullptr);
    ~TaskScheduler() override;

    std::string name() const override;
    bool init() override;
    bool start() override;
    void stop() override;
    void release() override;

    plane::common::TaskState current_task_state() const override;

    /// 两阶段接线：Communication 构造完成后注入，用于发送任务状态、告警和自检结果。
    void set_communication(plane::communication::CommunicationApi& communication);

    /// 等待当前异步调度队列及正在执行的单次派发空闲（主要供测试同步使用）。
    bool wait_idle_for(std::chrono::milliseconds timeout) const;

   private:
    enum class ControlKind { None, Command, Task, SelfCheck };

    struct ControlSnapshot {
        ControlKind kind = ControlKind::None;
        plane::common::TaskState task_state;
        std::string command_id;
        std::string type;
        std::string current_tree;
        std::string current_node;
    };

    using ControlTime = std::chrono::steady_clock::time_point;

    struct QueuedTask {
        plane::common::TaskInfo task;
        ControlTime received_at;
        std::uint64_t enqueue_seq = 0;
        std::optional<std::uint64_t> target_start_revision;
    };

    struct QueuedCommand {
        plane::common::Command command;
        ControlTime received_at;
        std::uint64_t enqueue_seq = 0;
    };

    using QueuedNormal = std::variant<QueuedTask, QueuedCommand>;

    void on_task_info(const plane::common::TaskInfo& task, ControlTime received_at);
    void on_command(const plane::common::Command& command, ControlTime received_at);
    void dispatch_worker_loop();
    void handle_task_info_dispatch(const plane::common::TaskInfo& task, ControlTime received_at,
                                   std::uint64_t enqueue_seq, std::optional<std::uint64_t> target_start_revision);
    void handle_command_dispatch(const plane::common::Command& command, ControlTime received_at,
                                 std::uint64_t enqueue_seq);
    void notify_dropped_pending_normal(const QueuedNormal& dropped, const std::string& reason, bool aborted_by_stop);
    void on_manual_takeover(const plane::flight_control::ManualTakeoverEvent& event);
    void on_rc_smooth_takeover(const plane::flight_control::RcSmoothTakeoverEvent& event);
    void on_engine_result(const TaskEngineResult& result);
    void on_execution_progress(const TaskProgress& progress);
    bool prepare_control(ControlTime received_at, const std::string& interruption,
                         TaskExecutionEngineApi::AbortMode mode);
    bool claim_control_locked(std::uint64_t execution_id, ControlSnapshot& snapshot);
    bool finish_control(const TaskEngineResult& result);
    void report_finished(ControlSnapshot snapshot, plane::common::TaskStatus status, const std::string& detail);
    void report_rejected_command(const plane::common::Command& command, const std::string& detail);
    void clear_control_locked();
    void report_task_state(const plane::common::TaskState& state);
    void report_self_check_result(const plane::common::SelfCheckResult& result);
    void send_alert(const std::string& detail, const std::string& type = "command_dispatch_failed");
    void report_error(const std::string& detail) const;

    plane::core::EventBus& event_bus_;
    const plane::core::AppConfig& config_;
    plane::communication::CommunicationApi* communication_ = nullptr;
    TaskExecutionEngineApi* engine_;

    /// 派发和飞控接管中止串行执行。等待引擎退出时不持有状态锁与队列锁。
    std::mutex dispatch_mutex_;
    std::atomic<std::uint64_t> emergency_epoch_{0};
    /// 异步调度队列锁（叶子锁，严禁持锁调用外部回调或获取 dispatch_mutex_）。
    mutable std::mutex queue_mutex_;
    mutable std::condition_variable queue_cv_;
    mutable std::condition_variable queue_idle_cv_;
    bool running_ = false;
    bool dispatch_busy_ = false;
    std::uint64_t next_enqueue_seq_ = 0;
    std::uint64_t last_emergency_seq_ = 0;
    ControlTime last_emergency_at_ = ControlTime::min();
    std::deque<QueuedCommand> emergency_queue_;
    std::optional<QueuedTask> pending_stop_;
    std::optional<QueuedNormal> pending_normal_;
    std::thread dispatch_worker_;

    ControlTime last_takeover_finished_at_ = ControlTime::min();
    mutable std::mutex mutex_;
    ControlKind control_ = ControlKind::None;
    std::uint64_t next_execution_id_ = 0;
    std::uint64_t execution_id_ = 0;
    std::string command_id_;
    std::string control_type_;
    std::string current_tree_;
    std::string current_node_;
    plane::common::TaskState task_state_;
    std::vector<plane::core::EventBus::ScopedSubscription> subscriptions_;
};

}  // namespace plane::task

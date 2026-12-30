#include "task/task_scheduler.h"

#include <exception>
#include <utility>

#include <magic_enum/magic_enum.hpp>
#include <spdlog/spdlog.h>

#include "communication/communication_events.h"

namespace plane::task {

namespace {

constexpr std::size_t kEmergencyQueueLimit = 64;

bool is_emergency_command(plane::common::CommandType type) {
    return type == plane::common::CommandType::Disarm || type == plane::common::CommandType::StopMotor;
}

}  // namespace

TaskScheduler::TaskScheduler(plane::core::EventBus& event_bus, const plane::core::AppConfig& config,
                             TaskExecutionEngineApi* engine)
    : event_bus_(event_bus), config_(config), engine_(engine) {}

TaskScheduler::~TaskScheduler() { stop(); }

std::string TaskScheduler::name() const { return "任务调度器"; }

bool TaskScheduler::init() {
    SPDLOG_INFO("模块初始化完成: {}", name());
    return true;
}

bool TaskScheduler::start() {
    using plane::communication::ReceivedControl;
    using ReceivedTask = ReceivedControl<plane::common::TaskInfo>;
    using ReceivedCommand = ReceivedControl<plane::common::Command>;
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (running_) {
            return true;
        }
        running_ = true;
        dispatch_busy_ = false;
        emergency_queue_.clear();
        pending_stop_.reset();
        pending_normal_.reset();
        dispatch_worker_ = std::thread([this]() { dispatch_worker_loop(); });
    }
    if (subscriptions_.empty()) {
        subscriptions_.push_back(event_bus_.subscribe_scoped<ReceivedTask>(
            plane::communication::events::kTaskInfoReceived,
            [this](const ReceivedTask& request) { on_task_info(request.value, request.received_at); }));
        subscriptions_.push_back(event_bus_.subscribe_scoped<ReceivedCommand>(
            plane::communication::events::kCommandReceived,
            [this](const ReceivedCommand& request) { on_command(request.value, request.received_at); }));
        subscriptions_.push_back(event_bus_.subscribe_scoped<plane::flight_control::ManualTakeoverEvent>(
            plane::flight_control::events::kManualTakeover,
            [this](const plane::flight_control::ManualTakeoverEvent& event) { on_manual_takeover(event); }));
        subscriptions_.push_back(event_bus_.subscribe_scoped<plane::flight_control::RcSmoothTakeoverEvent>(
            plane::flight_control::events::kRcSmoothTakeover,
            [this](const plane::flight_control::RcSmoothTakeoverEvent& event) { on_rc_smooth_takeover(event); }));
        subscriptions_.push_back(event_bus_.subscribe_scoped<TaskEngineResult>(
            events::kEngineResult, [this](const TaskEngineResult& result) { on_engine_result(result); }));
        subscriptions_.push_back(event_bus_.subscribe_scoped<TaskProgress>(
            events::kExecutionProgress, [this](const TaskProgress& progress) { on_execution_progress(progress); }));
    }
    SPDLOG_INFO("模块启动完成: {}", name());
    return true;
}

void TaskScheduler::stop() {
    if (engine_ != nullptr) {
        engine_->cancel_cleanup();
    }
    std::thread worker;
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        running_ = false;
        emergency_queue_.clear();
        pending_stop_.reset();
        pending_normal_.reset();
        worker = std::move(dispatch_worker_);
    }
    queue_cv_.notify_all();
    queue_idle_cv_.notify_all();
    if (worker.joinable()) {
        worker.join();
    }
    // 必须在释放内部互斥锁后退订，排空在途 EventBus 回调并防止 AB-BA 死锁。
    subscriptions_.clear();
    {
        std::lock_guard<std::mutex> dispatch_lock(dispatch_mutex_);
        std::lock_guard<std::mutex> lock(mutex_);
        clear_control_locked();
        communication_ = nullptr;
    }
}

void TaskScheduler::release() {}

void TaskScheduler::set_communication(plane::communication::CommunicationApi& communication) {
    communication_ = &communication;
}

plane::common::TaskState TaskScheduler::current_task_state() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return task_state_;
}

bool TaskScheduler::wait_idle_for(std::chrono::milliseconds timeout) const {
    std::unique_lock<std::mutex> lock(queue_mutex_);
    return queue_idle_cv_.wait_for(lock, timeout, [this]() {
        return !dispatch_busy_ && emergency_queue_.empty() && !pending_stop_.has_value() &&
               !pending_normal_.has_value();
    });
}

bool TaskScheduler::prepare_control(ControlTime received_at, const std::string& interruption,
                                    TaskExecutionEngineApi::AbortMode mode) {
    const bool emergency = mode == TaskExecutionEngineApi::AbortMode::Emergency;
    bool running = false;
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        running = running_;
    }
    if (!running || (!emergency && received_at <= last_takeover_finished_at_)) {
        return false;
    }
    std::uint64_t previous_execution;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        previous_execution = execution_id_;
    }
    // abort 会等待执行线程退出；结果回调仍须能取得状态锁并认领自然结束。
    if (engine_ != nullptr &&
        ((!emergency && !engine_->control_can_advance()) || !engine_->abort_with_mode(mode))) {
        return false;
    }
    finish_control({previous_execution, plane::common::TaskStatus::Aborted, interruption, {}, {}});
    return true;
}

void TaskScheduler::clear_control_locked() {
    control_ = ControlKind::None;
    execution_id_ = 0;
    command_id_.clear();
    control_type_.clear();
    current_tree_.clear();
    current_node_.clear();
    task_state_ = plane::common::TaskState{};
}

bool TaskScheduler::claim_control_locked(std::uint64_t execution_id, ControlSnapshot& snapshot) {
    if (control_ == ControlKind::None || execution_id == 0 || execution_id_ != execution_id) {
        return false;
    }
    snapshot = {control_, task_state_, command_id_, control_type_, current_tree_, current_node_};
    clear_control_locked();
    return true;
}

bool TaskScheduler::finish_control(const TaskEngineResult& result) {
    ControlSnapshot snapshot;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!claim_control_locked(result.execution_id, snapshot)) {
            return false;
        }
    }
    if (!result.currentBehaviorTree.empty()) snapshot.current_tree = result.currentBehaviorTree;
    if (!result.currentNode.empty()) snapshot.current_node = result.currentNode;
    if (result.geofence_triggered) {
        const bool task = snapshot.kind == ControlKind::Task;
        std::string alert_detail =
            task ? "触发地理围栏限制，当前任务已中止（taskId=" + snapshot.task_state.taskId + " taskCode=" +
                       snapshot.type + "）"
                 : "触发地理围栏限制，当前指令已中止（commandId=" + snapshot.command_id + " type=" + snapshot.type +
                       "）";
        if (!snapshot.current_node.empty()) {
            alert_detail += " currentNode=" + snapshot.current_node;
        }
        if (!result.detail.empty()) {
            alert_detail += "，" + result.detail;
        }
        SPDLOG_WARN("{}", alert_detail);
        send_alert(alert_detail, "geofence_triggered");
    }
    report_finished(std::move(snapshot), result.status, result.detail);
    return true;
}

void TaskScheduler::report_finished(ControlSnapshot snapshot, plane::common::TaskStatus status,
                                    const std::string& result_detail) {
    using plane::common::TaskStatus;
    const bool task = snapshot.kind == ControlKind::Task;
    const bool self_check = snapshot.kind == ControlKind::SelfCheck;
    std::string reason = result_detail;
    if (reason.empty()) {
        if (self_check) {
            reason = status == TaskStatus::Completed ? "已确认解锁并恢复上锁" : "自检执行失败，未确认恢复上锁";
        } else {
            reason = status == TaskStatus::Completed ? "执行完成"
                     : status == TaskStatus::Aborted ? "执行已中止"
                                                     : "执行失败，未提供详情";
        }
    }
    std::string detail = task ? "任务结束：taskId=" + snapshot.task_state.taskId + " taskCode=" + snapshot.type
                              : "指令结束：commandId=" + snapshot.command_id + " type=" + snapshot.type;
    detail += " status=" + std::string(magic_enum::enum_name(status));
    if (!snapshot.current_tree.empty()) detail += " currentBehaviorTree=" + snapshot.current_tree;
    if (!snapshot.current_node.empty()) detail += " currentNode=" + snapshot.current_node;
    detail += "，" + reason;
    SPDLOG_INFO("{}", detail);
    // 任务/指令结束摘要与告警按规范须立即刷盘。
    if (auto logger = spdlog::default_logger()) {
        logger->flush();
    }
    send_alert(detail, task ? "task_finished" : "command_finished");
    if (task) {
        snapshot.task_state.status = status;
        snapshot.task_state.currentBehaviorTree = snapshot.current_tree;
        snapshot.task_state.currentNode = snapshot.current_node;
        report_task_state(snapshot.task_state);
    } else if (self_check) {
        report_self_check_result({snapshot.command_id, status == TaskStatus::Completed, reason});
    } else if (status == TaskStatus::Failed) {
        const std::string failure =
            "指令执行失败：commandId=" + snapshot.command_id + " type=" + snapshot.type + "，" + reason;
        report_error(failure);
        send_alert(failure);
    }
}

void TaskScheduler::report_rejected_command(const plane::common::Command& command, const std::string& reason) {
    if (command.type == plane::common::CommandType::SelfCheck) {
        report_self_check_result({command.commandId, false, reason});
    }
    const std::string detail = "指令未开始：commandId=" + command.commandId + " type=" +
                               std::string(magic_enum::enum_name(command.type)) + " status=Failed，" + reason;
    send_alert(detail, "command_finished");
}

void TaskScheduler::notify_dropped_pending_normal(const QueuedNormal& dropped, const std::string& reason,
                                                  bool aborted_by_stop) {
    if (const auto* queued_task = std::get_if<QueuedTask>(&dropped)) {
        const std::string type(magic_enum::enum_name(queued_task->task.taskCode));
        const auto status = aborted_by_stop ? plane::common::TaskStatus::Aborted : plane::common::TaskStatus::Failed;
        const std::string prefix = aborted_by_stop ? "任务结束：" : "任务未开始：";
        const std::string detail = prefix + "taskId=" + queued_task->task.taskId + " taskCode=" + type +
                                   " status=" + std::string(magic_enum::enum_name(status)) + "，" + reason;
        if (aborted_by_stop) {
            SPDLOG_INFO("{}", detail);
        } else {
            SPDLOG_WARN("{}", detail);
        }
        send_alert(detail, "task_finished");
        plane::common::TaskState state;
        state.taskId = queued_task->task.taskId;
        state.status = status;
        report_task_state(state);
        return;
    }
    const auto& queued_cmd = std::get<QueuedCommand>(dropped);
    SPDLOG_WARN("排队指令已取消: commandId={} type={} reason={}", queued_cmd.command.commandId,
                magic_enum::enum_name(queued_cmd.command.type), reason);
    report_rejected_command(queued_cmd.command, reason);
}

void TaskScheduler::on_task_info(const plane::common::TaskInfo& task, ControlTime received_at) {
    std::optional<std::uint64_t> target_start_revision;
    if (task.taskAction == plane::common::TaskAction::Start && engine_ != nullptr) {
        // 在接收线程与 GcsTarget 严格同序快照目标版本，防止排队期间新到达实时帧被跳过或清空。
        target_start_revision = engine_->snapshot_target_revision();
    }

    std::optional<QueuedNormal> dropped;
    std::string dropped_reason;
    bool dropped_by_stop = false;
    bool ignored_by_emergency = false;
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (!running_) {
            return;
        }
        if (received_at < last_emergency_at_) {
            ignored_by_emergency = true;
        } else if (task.taskAction == plane::common::TaskAction::Stop) {
            if (pending_normal_.has_value()) {
                if (const auto* queued_task = std::get_if<QueuedTask>(&*pending_normal_);
                    queued_task != nullptr && queued_task->task.taskAction == plane::common::TaskAction::Start &&
                    queued_task->task.taskId == task.taskId) {
                    dropped = std::move(pending_normal_);
                    pending_normal_.reset();
                    dropped_reason = "收到任务停止请求";
                    dropped_by_stop = true;
                }
            }
            if (!dropped_by_stop) {
                const std::uint64_t seq = ++next_enqueue_seq_;
                pending_stop_ = QueuedTask{task, received_at, seq, std::nullopt};
                queue_cv_.notify_one();
            }
        } else {
            if (pending_normal_.has_value()) {
                dropped = std::move(pending_normal_);
                dropped_reason = "排队期间被新任务替换（taskId=" + task.taskId + "）";
            }
            const std::uint64_t seq = ++next_enqueue_seq_;
            pending_normal_ = QueuedTask{task, received_at, seq, target_start_revision};
            queue_cv_.notify_one();
        }
    }

    if (ignored_by_emergency) {
        SPDLOG_WARN("忽略早于紧急指令（StopMotor/Disarm）收到的任务: taskId={}", task.taskId);
        if (task.taskAction == plane::common::TaskAction::Start) {
            const std::string type(magic_enum::enum_name(task.taskCode));
            send_alert("任务未开始：taskId=" + task.taskId + " taskCode=" + type +
                           " status=Failed，被紧急指令抢占，任务未启动",
                       "task_finished");
            plane::common::TaskState state;
            state.taskId = task.taskId;
            state.status = plane::common::TaskStatus::Failed;
            report_task_state(state);
        }
        return;
    }
    if (dropped.has_value()) {
        notify_dropped_pending_normal(*dropped, dropped_reason, dropped_by_stop);
        if (dropped_by_stop) {
            SPDLOG_INFO("任务中止: taskId={}", task.taskId);
        }
    }
}

void TaskScheduler::on_command(const plane::common::Command& command, ControlTime received_at) {
    const bool priority = is_emergency_command(command.type);
    if (priority) {
        emergency_epoch_.fetch_add(1, std::memory_order_acq_rel);
        if (engine_ != nullptr) {
            // StopMotor/Disarm 在全场景下具有第一优先级：入队前无锁即时打断在途慢清理。
            engine_->cancel_cleanup();
        }
    }

    std::optional<QueuedNormal> dropped;
    std::string dropped_reason;
    bool rejected_by_emergency = false;
    bool rejected_self_check_busy = false;
    bool dropped_oldest_emergency = false;
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (!running_) {
            return;
        }
        if (priority) {
            const std::uint64_t seq = ++next_enqueue_seq_;
            last_emergency_seq_ = seq;
            if (received_at > last_emergency_at_) {
                last_emergency_at_ = received_at;
            }
            if (pending_stop_.has_value() &&
                (pending_stop_->enqueue_seq < last_emergency_seq_ || pending_stop_->received_at < last_emergency_at_)) {
                pending_stop_.reset();
            }
            if (pending_normal_.has_value()) {
                const auto [normal_seq, normal_time] = std::visit(
                    [](const auto& item) { return std::make_pair(item.enqueue_seq, item.received_at); },
                    *pending_normal_);
                if (normal_seq < last_emergency_seq_ || normal_time < last_emergency_at_) {
                    dropped = std::move(pending_normal_);
                    pending_normal_.reset();
                    dropped_reason = "被紧急指令（" + std::string(magic_enum::enum_name(command.type)) + "）抢占";
                }
            }
            if (emergency_queue_.size() >= kEmergencyQueueLimit) {
                emergency_queue_.pop_front();
                dropped_oldest_emergency = true;
            }
            emergency_queue_.push_back(QueuedCommand{command, received_at, seq});
            queue_cv_.notify_one();
        } else if (received_at < last_emergency_at_) {
            rejected_by_emergency = true;
        } else if (command.type == plane::common::CommandType::SelfCheck && pending_normal_.has_value()) {
            rejected_self_check_busy = true;
        } else {
            if (pending_normal_.has_value()) {
                dropped = std::move(pending_normal_);
                dropped_reason = "排队期间被新指令替换（commandId=" + command.commandId + " type=" +
                                 std::string(magic_enum::enum_name(command.type)) + "）";
            }
            const std::uint64_t seq = ++next_enqueue_seq_;
            pending_normal_ = QueuedCommand{command, received_at, seq};
            queue_cv_.notify_one();
        }
    }

    if (dropped_oldest_emergency) {
        SPDLOG_WARN("任务调度器紧急指令队列已满，丢弃最旧紧急指令");
    }
    if (rejected_by_emergency) {
        SPDLOG_WARN("忽略早于紧急指令（StopMotor/Disarm）收到的指令: commandId={} type={}", command.commandId,
                    magic_enum::enum_name(command.type));
        report_rejected_command(command, "被紧急指令抢占，指令未执行");
        return;
    }
    if (rejected_self_check_busy) {
        report_rejected_command(command, "飞机正在执行任务或指令，无法开始自检");
        return;
    }
    if (dropped.has_value()) {
        notify_dropped_pending_normal(*dropped, dropped_reason, false);
    }
}

void TaskScheduler::dispatch_worker_loop() {
    while (true) {
        std::optional<QueuedCommand> emergency_item;
        std::optional<QueuedTask> stop_item;
        std::optional<QueuedNormal> normal_item;
        {
            std::unique_lock<std::mutex> lock(queue_mutex_);
            queue_cv_.wait(lock, [this]() {
                return !running_ || !emergency_queue_.empty() || pending_stop_.has_value() ||
                       pending_normal_.has_value();
            });
            if (!running_) {
                dispatch_busy_ = false;
                queue_idle_cv_.notify_all();
                break;
            }
            if (!emergency_queue_.empty()) {
                emergency_item = std::move(emergency_queue_.front());
                emergency_queue_.pop_front();
            } else if (pending_stop_.has_value()) {
                stop_item = std::move(pending_stop_);
                pending_stop_.reset();
            } else if (pending_normal_.has_value()) {
                normal_item = std::move(pending_normal_);
                pending_normal_.reset();
            } else {
                continue;
            }
            dispatch_busy_ = true;
        }

        try {
            if (emergency_item.has_value()) {
                handle_command_dispatch(emergency_item->command, emergency_item->received_at,
                                        emergency_item->enqueue_seq);
            } else if (stop_item.has_value()) {
                handle_task_info_dispatch(stop_item->task, stop_item->received_at, stop_item->enqueue_seq,
                                          stop_item->target_start_revision);
            } else if (normal_item.has_value()) {
                if (const auto* queued_task = std::get_if<QueuedTask>(&*normal_item)) {
                    handle_task_info_dispatch(queued_task->task, queued_task->received_at, queued_task->enqueue_seq,
                                              queued_task->target_start_revision);
                } else {
                    const auto& queued_cmd = std::get<QueuedCommand>(*normal_item);
                    handle_command_dispatch(queued_cmd.command, queued_cmd.received_at, queued_cmd.enqueue_seq);
                }
            }
        } catch (const std::exception& e) {
            report_error(std::string("任务调度派发异常: ") + e.what());
        } catch (...) {
            report_error("任务调度派发异常: 未知异常");
        }

        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            dispatch_busy_ = false;
            if (emergency_queue_.empty() && !pending_stop_.has_value() && !pending_normal_.has_value()) {
                queue_idle_cv_.notify_all();
            }
        }
    }
}

void TaskScheduler::handle_task_info_dispatch(const plane::common::TaskInfo& task, ControlTime received_at,
                                              std::uint64_t enqueue_seq,
                                              std::optional<std::uint64_t> target_start_revision) {
    std::lock_guard<std::mutex> dispatch_lock(dispatch_mutex_);
    ControlTime last_emergency = ControlTime::min();
    std::uint64_t last_emergency_seq = 0;
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (!running_) {
            return;
        }
        last_emergency = last_emergency_at_;
        last_emergency_seq = last_emergency_seq_;
    }
    if (enqueue_seq < last_emergency_seq || received_at < last_emergency) {
        SPDLOG_WARN("忽略早于紧急指令（StopMotor/Disarm）收到的任务: taskId={}", task.taskId);
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (control_ == ControlKind::SelfCheck) {
            SPDLOG_WARN("飞机自检中，拒绝任务: taskId={}", task.taskId);
            return;
        }
    }
    if (task.taskAction == plane::common::TaskAction::Stop) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (control_ != ControlKind::Task || task_state_.taskId != task.taskId) {
                SPDLOG_WARN("忽略不匹配的任务停止: taskId={}", task.taskId);
                return;
            }
        }
        if (prepare_control(received_at, "收到任务停止请求", TaskExecutionEngineApi::AbortMode::HoldNonOffboard)) {
            SPDLOG_INFO("任务中止: taskId={}", task.taskId);
        }
        return;
    }
    if (task.taskAction != plane::common::TaskAction::Start) {
        SPDLOG_WARN("忽略未知任务动作: taskId={}", task.taskId);
        return;
    }

    if (received_at <= last_takeover_finished_at_) {
        SPDLOG_WARN("忽略接管清理完成前收到的任务: taskId={}", task.taskId);
        return;
    }

    const std::uint64_t epoch = emergency_epoch_.load(std::memory_order_acquire);
    std::string geofence_reason;
    if (engine_ != nullptr && !engine_->allow_task_start(task, geofence_reason)) {
        const std::string type(magic_enum::enum_name(task.taskCode));
        const std::string geofence_detail =
            "地理围栏拒绝启动任务：taskId=" + task.taskId + " taskCode=" + type + "，" + geofence_reason;
        SPDLOG_WARN("{}", geofence_detail);
        send_alert(geofence_detail, "geofence_triggered");
        const std::string finished_detail =
            "任务未开始：taskId=" + task.taskId + " taskCode=" + type + " status=Failed，" + geofence_reason;
        send_alert(finished_detail, "task_finished");
        plane::common::TaskState failed_state;
        failed_state.taskId = task.taskId;
        failed_state.status = plane::common::TaskStatus::Failed;
        report_task_state(failed_state);
        return;
    }

    if (!prepare_control(received_at, "被新任务替换（taskId=" + task.taskId + "）",
                         TaskExecutionEngineApi::AbortMode::HoldNonOffboard)) {
        SPDLOG_WARN("忽略接管核对或清理期间收到的任务: taskId={}", task.taskId);
        return;
    }
    if (emergency_epoch_.load(std::memory_order_acquire) != epoch) {
        SPDLOG_WARN("清理期间收到紧急指令（StopMotor/Disarm），放弃启动任务: taskId={}", task.taskId);
        return;
    }
    const auto execution_id = ++next_execution_id_;
    const std::string type(magic_enum::enum_name(task.taskCode));
    {
        std::lock_guard<std::mutex> lock(mutex_);
        control_ = ControlKind::Task;
        execution_id_ = execution_id;
        control_type_ = type;
        task_state_.taskId = task.taskId;
        task_state_.status = plane::common::TaskStatus::Pending;
    }
    // 引擎可在 start 返回前同步发布结果，开始事件必须先入队。
    send_alert("开始执行任务：taskId=" + task.taskId + " taskCode=" + type +
                   (task.targetTrackId.empty() ? "" : " targetTrackId=" + task.targetTrackId),
               "task_started");
    std::string error;
    if (engine_ != nullptr && engine_->start_with_target_revision(execution_id, task, target_start_revision, error)) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (execution_id_ == execution_id) {
            task_state_.status = plane::common::TaskStatus::InProgress;
        }
        SPDLOG_INFO("任务接收并启动: taskId={}", task.taskId);
        return;
    }
    if (engine_ == nullptr) error = "执行引擎未接入";
    const std::string detail = "任务启动失败: " + error;
    on_engine_result({execution_id, plane::common::TaskStatus::Failed, detail, {}, {}});
    report_error(detail);
}

void TaskScheduler::handle_command_dispatch(const plane::common::Command& command, ControlTime received_at,
                                            std::uint64_t enqueue_seq) {
    using plane::common::CommandType;
    const bool priority = is_emergency_command(command.type);
    std::lock_guard<std::mutex> dispatch_lock(dispatch_mutex_);
    ControlTime last_emergency = ControlTime::min();
    std::uint64_t last_emergency_seq = 0;
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (!running_) {
            return;
        }
        last_emergency = last_emergency_at_;
        last_emergency_seq = last_emergency_seq_;
    }
    const std::uint64_t epoch = emergency_epoch_.load(std::memory_order_acquire);
    const bool self_check = command.type == CommandType::SelfCheck;
    if (!priority && (enqueue_seq < last_emergency_seq || received_at < last_emergency)) {
        SPDLOG_WARN("忽略早于紧急指令（StopMotor/Disarm）收到的指令: commandId={} type={}", command.commandId,
                    magic_enum::enum_name(command.type));
        if (self_check) {
            report_rejected_command(command, "被紧急指令抢占，自检未开始");
        }
        return;
    }
    ControlKind current;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        current = control_;
    }
    if (self_check && current != ControlKind::None) {
        report_rejected_command(command, "飞机正在执行任务或指令，无法开始自检");
        return;
    }
    if (current == ControlKind::SelfCheck && !priority) {
        const std::string detail = "飞机自检中，拒绝指令（commandId=" + command.commandId + "）";
        SPDLOG_WARN("{}", detail);
        send_alert(detail);
        report_rejected_command(command, detail);
        return;
    }
    if (!priority && received_at <= last_takeover_finished_at_) {
        SPDLOG_WARN("忽略接管清理完成前收到的指令: commandId={}", command.commandId);
        if (self_check) {
            report_rejected_command(command, "飞控接管清理中，无法开始自检");
        }
        return;
    }
    std::string geofence_reason;
    if (!priority && engine_ != nullptr && !engine_->allow_command_start(command, geofence_reason)) {
        const std::string type(magic_enum::enum_name(command.type));
        const std::string geofence_detail =
            "地理围栏拒绝启动指令：commandId=" + command.commandId + " type=" + type + "，" + geofence_reason;
        SPDLOG_WARN("{}", geofence_detail);
        send_alert(geofence_detail, "geofence_triggered");
        send_alert(geofence_detail);
        report_rejected_command(command, geofence_reason);
        return;
    }
    const std::string type(magic_enum::enum_name(command.type));
    const std::string interruption = current == ControlKind::SelfCheck
        ? "自检被 " + type + " 指令中止，未确认恢复上锁"
        : "被新指令替换（commandId=" + command.commandId + " type=" + type + "）";
    const auto abort_mode =
        priority ? TaskExecutionEngineApi::AbortMode::Emergency : TaskExecutionEngineApi::AbortMode::Normal;
    if (!prepare_control(received_at, interruption, abort_mode)) {
        if (self_check) {
            report_rejected_command(command, "飞控接管核对或清理中，无法开始自检");
        } else {
            SPDLOG_WARN("忽略接管核对或清理期间收到的指令: commandId={}", command.commandId);
        }
        return;
    }
    if (!priority && emergency_epoch_.load(std::memory_order_acquire) != epoch) {
        SPDLOG_WARN("清理期间收到紧急指令（StopMotor/Disarm），放弃启动指令: commandId={} type={}",
                    command.commandId, type);
        if (self_check) {
            report_rejected_command(command, "被紧急指令抢占，自检未开始");
        }
        return;
    }
    const auto execution_id = ++next_execution_id_;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        control_ = self_check ? ControlKind::SelfCheck : ControlKind::Command;
        execution_id_ = execution_id;
        command_id_ = command.commandId;
        control_type_ = type;
    }
    send_alert("开始执行指令：commandId=" + command.commandId + " type=" + type, "command_started");
    std::string error;
    if (engine_ != nullptr && engine_->start_command(execution_id, command, error)) {
        SPDLOG_INFO("指令已派发: commandId={}", command.commandId);
        return;
    }
    if (engine_ == nullptr) error = "执行引擎未接入";
    const std::string detail = self_check ? "自检派发失败：" + error : "指令派发失败：" + error;
    on_engine_result({execution_id, plane::common::TaskStatus::Failed, detail, {}, {}});
}

void TaskScheduler::on_manual_takeover(const plane::flight_control::ManualTakeoverEvent& event) {
    std::lock_guard<std::mutex> dispatch_lock(dispatch_mutex_);
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (!running_) return;
    }
    ControlSnapshot snapshot;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        // 先认领终态，再等待执行线程退出，防止自检的同步结果重复上报。
        if (!claim_control_locked(event.execution_id, snapshot)) return;
    }
    if (engine_ != nullptr) engine_->abort_with_mode(TaskExecutionEngineApi::AbortMode::Takeover);
    last_takeover_finished_at_ = std::chrono::steady_clock::now();
    std::string detail = "检测到接管：previous=" + event.previous_flight_mode + " value=" + event.flight_mode +
                         "，停止自动控制";
    if (snapshot.kind == ControlKind::Task) {
        detail += "，当前任务已中止（taskId=" + snapshot.task_state.taskId + "）";
    } else {
        detail += "，当前指令已中止（commandId=" + snapshot.command_id + "）";
    }
    SPDLOG_WARN("{}", detail);
    send_alert(detail, "manual_takeover");
    const std::string reason = snapshot.kind == ControlKind::SelfCheck
        ? "飞控切入接管模式 " + event.flight_mode + "，自检中止，未确认恢复上锁"
        : "人工接管（previous=" + event.previous_flight_mode + " value=" + event.flight_mode + "），停止自动控制";
    report_finished(std::move(snapshot), plane::common::TaskStatus::Aborted, reason);
}

void TaskScheduler::on_rc_smooth_takeover(const plane::flight_control::RcSmoothTakeoverEvent& event) {
    std::lock_guard<std::mutex> dispatch_lock(dispatch_mutex_);
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (!running_) {
            return;
        }
    }
    if (event.triggered_at != ControlTime{} && event.triggered_at <= last_takeover_finished_at_) {
        SPDLOG_INFO("忽略接管清理完成前触发的遥控器平滑接管事件: channel={} pwm_us={}", event.channel, event.pwm_us);
        return;
    }
    std::uint64_t previous_execution = 0;
    ControlKind current = ControlKind::None;
    std::string current_type;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        current = control_;
        previous_execution = execution_id_;
        current_type = control_type_;
    }
    if (current == ControlKind::None || previous_execution == 0) {
        SPDLOG_INFO("当前无活跃自动控制，忽略遥控器平滑接管通道触发: channel={} pwm_us={} flight_mode={}",
                    event.channel, event.pwm_us, event.flight_mode);
        return;
    }
    if (current == ControlKind::Command && (current_type == "StopMotor" || current_type == "Disarm")) {
        SPDLOG_WARN("当前正在执行紧急指令（{}），忽略遥控器平滑接管通道触发: channel={} pwm_us={}", current_type,
                    event.channel, event.pwm_us);
        return;
    }
    if (engine_ != nullptr && !engine_->control_can_advance()) {
        SPDLOG_INFO("飞控已处于模式切换硬接管或核对状态，遥控器平滑接管让位处理: channel={} pwm_us={}",
                    event.channel, event.pwm_us);
        return;
    }
    const std::uint64_t epoch = emergency_epoch_.load(std::memory_order_acquire);
    if (engine_ != nullptr && !engine_->abort_with_mode(TaskExecutionEngineApi::AbortMode::RcSmoothTakeover)) {
        // 清理期间若发生飞行模式开关硬接管，保留控制权与门控给随后的 on_manual_takeover 完整处理。
        return;
    }
    const bool interrupted_by_emergency = emergency_epoch_.load(std::memory_order_acquire) != epoch;
    if (!interrupted_by_emergency) {
        last_takeover_finished_at_ = std::chrono::steady_clock::now();
    }
    ControlSnapshot snapshot;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!claim_control_locked(previous_execution, snapshot)) {
            return;
        }
    }
    std::string detail = "检测到遥控器平滑接管（channel=" + std::to_string(event.channel) + " 1->0 pwm_us=" +
                         std::to_string(event.pwm_us) + " flight_mode=" + event.flight_mode + "），";
    detail += interrupted_by_emergency ? "平滑过程被紧急指令抢占，停止自动控制" : "已执行安全平滑退出，停止自动控制";
    if (snapshot.kind == ControlKind::Task) {
        detail += "，当前任务已中止（taskId=" + snapshot.task_state.taskId + "）";
    } else {
        detail += "，当前指令已中止（commandId=" + snapshot.command_id + "）";
    }
    SPDLOG_WARN("{}", detail);
    send_alert(detail, "manual_takeover");
    const std::string reason =
        snapshot.kind == ControlKind::SelfCheck
            ? "遥控器平滑接管通道触发（channel=" + std::to_string(event.channel) + "），自检中止，已尝试恢复上锁"
            : "遥控器平滑接管（channel=" + std::to_string(event.channel) + " 1->0 pwm_us=" +
                  std::to_string(event.pwm_us) + " flight_mode=" + event.flight_mode + "），已执行安全平滑退出";
    report_finished(std::move(snapshot), plane::common::TaskStatus::Aborted, reason);
}

void TaskScheduler::on_engine_result(const TaskEngineResult& result) { finish_control(result); }

void TaskScheduler::on_execution_progress(const TaskProgress& progress) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (control_ == ControlKind::None || execution_id_ != progress.execution_id) return;
    current_tree_ = progress.currentBehaviorTree;
    current_node_ = progress.currentNode;
    if (control_ == ControlKind::Task) {
        task_state_.currentBehaviorTree = progress.currentBehaviorTree;
        task_state_.currentNode = progress.currentNode;
    }
}

void TaskScheduler::report_task_state(const plane::common::TaskState& state) {
    if (communication_ == nullptr || !communication_->sendToStation(state)) {
        SPDLOG_ERROR("任务状态发送失败: taskId={} status={}", state.taskId, magic_enum::enum_name(state.status));
    }
}

void TaskScheduler::report_self_check_result(const plane::common::SelfCheckResult& result) {
    if (result.success) {
        SPDLOG_INFO("自检通过: commandId={} detail={}", result.commandId, result.detail);
    } else {
        SPDLOG_WARN("自检失败: commandId={} detail={}", result.commandId, result.detail);
    }
    if (communication_ == nullptr || !communication_->sendToStation(result)) {
        SPDLOG_ERROR("自检结果发送失败: commandId={}", result.commandId);
    }
}

void TaskScheduler::send_alert(const std::string& detail, const std::string& type) {
    if (communication_ == nullptr) {
        SPDLOG_ERROR("通信模块未接入，告警未发送: {}", detail);
        return;
    }
    plane::common::Alert alert{type, detail};
    if (!communication_->sendToStation(alert)) {
        SPDLOG_ERROR("告警发送失败: {}", detail);
    }
}

void TaskScheduler::report_error(const std::string& detail) const {
    SPDLOG_ERROR("任务调度器错误: {}", detail);
    TaskSchedulerError event;
    event.detail = detail;
    event_bus_.publish(events::kError, event);
}

}  // namespace plane::task

#include <chrono>
#include <condition_variable>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <variant>
#include <vector>

#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include "communication/communication_events.h"
#include "task/task_scheduler.h"

namespace {

using namespace plane;
using Clock = std::chrono::steady_clock;

void require(bool condition, const std::string& detail) {
    if (!condition) {
        throw std::runtime_error(detail);
    }
}

class CapturedLogs {
   public:
    CapturedLogs() : output_(&buffer_), previous_(spdlog::default_logger()) {
        auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(output_);
        auto logger = std::make_shared<spdlog::logger>("takeover-test", sink);
        logger->set_pattern("%v");
        // 关闭级别触发刷新，仅显式 flush 才将捕获内容标记为已刷新。
        logger->flush_on(spdlog::level::off);
        spdlog::set_default_logger(logger);
    }

    ~CapturedLogs() { spdlog::set_default_logger(previous_); }

    std::string text() const { return buffer_.str(); }
    std::string flushed_text() const { return buffer_.flushed; }
    std::size_t flush_count() const { return buffer_.flushes; }

    std::size_t takeover_count() const {
        const auto logs = text();
        std::size_t count = 0;
        for (auto pos = logs.find("检测到接管："); pos != std::string::npos;
             pos = logs.find("检测到接管：", pos + 1)) {
            ++count;
        }
        return count;
    }

   private:
    class CaptureBuffer final : public std::stringbuf {
       public:
        std::string flushed;
        std::size_t flushes = 0;

       protected:
        int sync() override {
            flushed = str();
            ++flushes;
            return 0;
        }
    };

    CaptureBuffer buffer_;
    std::ostream output_;
    std::shared_ptr<spdlog::logger> previous_;
};

class TestEngine final : public task::TaskExecutionEngineApi {
   public:
    bool start(std::uint64_t execution_id, const common::TaskInfo&, std::string& error) override {
        if (!task_start_error.empty()) {
            error = task_start_error;
            return false;
        }
        starts.push_back(execution_id);
        if (task_start_hook) task_start_hook(execution_id);
        return true;
    }

    bool start_command(std::uint64_t execution_id, const common::Command& command, std::string& error) override {
        if (command.type == common::CommandType::SelfCheck && !self_check_start_error.empty()) {
            error = self_check_start_error;
            return false;
        }
        if (!command_start_error.empty()) {
            error = command_start_error;
            return false;
        }
        starts.push_back(execution_id);
        commands.push_back(command.type);
        if (command_start_hook) command_start_hook(execution_id);
        return true;
    }

    bool abort(bool acknowledge_takeover) override {
        return abort_with_mode(acknowledge_takeover ? AbortMode::Takeover : AbortMode::Normal);
    }

    bool abort_with_mode(AbortMode mode) override {
        abort_modes.push_back(mode);
        if (mode == AbortMode::Takeover) {
            ++takeover_aborts;
            gate_open = true;
            return true;
        }
        if (mode == AbortMode::Emergency) {
            ++emergency_aborts;
            if (abort_hook) {
                auto hook = std::move(abort_hook);
                abort_hook = {};
                hook();
            }
            gate_open = true;
            return true;
        }
        ++aborts;
        if (abort_hook) {
            auto hook = std::move(abort_hook);
            abort_hook = {};
            hook();
        }
        if (takeover_during_abort) {
            takeover_during_abort = false;
            gate_open = false;
        }
        return gate_open;
    }

    bool control_can_advance() const override { return gate_open; }
    void cancel_cleanup() override {
        ++cleanup_cancels;
        if (cancel_cleanup_hook) {
            cancel_cleanup_hook();
        }
    }

    std::vector<std::uint64_t> starts;
    std::vector<common::CommandType> commands;
    std::vector<AbortMode> abort_modes;
    std::string task_start_error;
    std::string self_check_start_error;
    std::string command_start_error;
    std::function<void(std::uint64_t)> task_start_hook;
    std::function<void(std::uint64_t)> command_start_hook;
    std::function<void()> abort_hook;
    std::function<void()> cancel_cleanup_hook;
    bool gate_open = true;
    bool takeover_during_abort = false;
    int aborts = 0;
    int takeover_aborts = 0;
    int emergency_aborts = 0;
    int cleanup_cancels = 0;
};

class TestCommunication final : public communication::CommunicationApi {
   public:
    bool sendToStation(const communication::OutgoingMessage& message) override {
        if (const auto* alert = std::get_if<common::Alert>(&message)) {
            alerts.push_back(*alert);
        }
        if (const auto* state = std::get_if<common::TaskState>(&message)) {
            states.push_back(*state);
        }
        if (const auto* result = std::get_if<common::SelfCheckResult>(&message)) {
            self_check_results.push_back(*result);
        }
        return true;
    }

    bool sendToPlane(const std::string&, const communication::OutgoingMessage&) override { return false; }
    bool sendToAll(const communication::OutgoingMessage&) override { return false; }
    bool queryAgent(const std::string&, common::Message&, std::string&, int) override { return false; }

    std::vector<common::Alert> alerts_of(const std::string& type) const {
        std::vector<common::Alert> selected;
        for (const auto& alert : alerts) {
            if (alert.type == type) selected.push_back(alert);
        }
        return selected;
    }

    std::vector<common::Alert> alerts;
    std::vector<common::TaskState> states;
    std::vector<common::SelfCheckResult> self_check_results;
};


std::string expect_lifecycle(const TestCommunication& communication, bool task, const std::string& id,
                             const std::string& status, const std::string& reason) {
    const std::string kind = task ? "task" : "command";
    const std::string start_prefix = task ? "开始执行任务：taskId=" + id + " "
                                         : "开始执行指令：commandId=" + id + " ";
    const std::string end_prefix = task ? "任务结束：taskId=" + id + " " : "指令结束：commandId=" + id + " ";
    std::vector<common::Alert> lifecycle;
    for (const auto& alert : communication.alerts) {
        if ((alert.type == kind + "_started" && alert.detail.rfind(start_prefix, 0) == 0) ||
            (alert.type == kind + "_finished" && alert.detail.rfind(end_prefix, 0) == 0)) {
            lifecycle.push_back(alert);
        }
    }
    require(lifecycle.size() == 2 && lifecycle.front().type == kind + "_started" &&
                lifecycle.back().type == kind + "_finished", "生命周期必须恰好开始、结束各一次，且顺序正确");
    require(lifecycle.back().detail.find("status=" + status) != std::string::npos &&
                lifecycle.back().detail.find(reason) != std::string::npos, "生命周期结束状态或原因不完整");
    return lifecycle.back().detail;
}

void task_scheduler_reports_takeover_once() {
    CapturedLogs logs;
    core::AppConfig config;
    core::EventBus bus;
    TestEngine engine;
    TestCommunication communication;
    task::TaskScheduler scheduler(bus, config, &engine);
    scheduler.set_communication(communication);
    require(scheduler.start(), "任务调度器启动失败");

    auto send_task = [&](const std::string& id) {
        common::TaskInfo task;
        task.taskId = id;
        task.taskCode = common::TaskCode::AntiUav;
        task.taskAction = common::TaskAction::Start;
        bus.publish(communication::events::kTaskInfoReceived, communication::ReceivedControl<common::TaskInfo>{
                                                               task, Clock::now()});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待任务派发空闲超时: " + id);
    };
    auto send_command = [&](const std::string& id, Clock::time_point received_at) {
        common::Command command;
        command.commandId = id;
        command.type = common::CommandType::Route;
        bus.publish(communication::events::kCommandReceived, communication::ReceivedControl<common::Command>{
                                                              command, received_at});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待指令派发空闲超时: " + id);
    };
    auto takeover = [&](std::uint64_t execution_id, const std::string& mode, const std::string& previous) {
        bus.publish(flight_control::events::kManualTakeover,
                    flight_control::ManualTakeoverEvent{execution_id, mode, previous});
    };

    send_task("task-1");
    require(engine.starts.size() == 1, "未启动第一个任务");
    const auto old_execution = engine.starts.back();
    bus.publish(task::events::kExecutionProgress, task::TaskProgress{old_execution, "AntiUav", "Midcourse"});
    const auto received_before_cleanup = Clock::now();

    engine.gate_open = false;
    send_command("during-hold-check", Clock::now());
    require(engine.starts.size() == 1, "核对 Hold 期间启动了新指令");

    takeover(old_execution, "Hold", "Offboard");
    takeover(old_execution, "Stabilized", "Hold");
    takeover(old_execution, "Posctl", "Stabilized");
    require(engine.takeover_aborts == 1, "快速切档造成重复中止");
    const auto first_takeovers = communication.alerts_of("manual_takeover");
    require(first_takeovers.size() == 1 &&
                first_takeovers.front().detail.find("previous=Offboard value=Hold") != std::string::npos &&
                first_takeovers.front().detail.find("停止自动控制") != std::string::npos &&
                first_takeovers.front().detail.find("当前任务已中止") != std::string::npos &&
                first_takeovers.front().detail.find("taskId=task-1") != std::string::npos,
            "接管告警未保留首次前后模式、停止自动控制操作与被中止任务");
    require(logs.takeover_count() == 1 &&
                logs.text().find(first_takeovers.front().detail) != std::string::npos,
            "接管操作日志应与告警内容一致，快速切档不得重复记录");
    require(communication.states.size() == 1 && communication.states.front().status == common::TaskStatus::Aborted &&
                communication.states.front().taskId == "task-1" &&
                communication.states.front().currentNode == "Midcourse" &&
                scheduler.current_task_state().status == common::TaskStatus::None,
            "任务没有恰好上报一次 Aborted 并恢复到无任务状态");

    expect_lifecycle(communication, true, "task-1", "Aborted", "currentNode=Midcourse");
    send_command("buffered-command", received_before_cleanup);
    require(engine.starts.size() == 1, "清理前收到的指令清理后仍被执行");
    send_command("new-command", Clock::now());
    require(engine.starts.size() == 2, "清理后未启动新指令");
    const auto current_execution = engine.starts.back();
    bus.publish(task::events::kEngineResult, task::TaskEngineResult{old_execution, common::TaskStatus::Failed, "迟到"});
    takeover(old_execution, "Hold", "Offboard");

    // 新指令替换与飞控接管同时发生时，飞控先取得旧执行的中止权。
    engine.takeover_during_abort = true;
    send_command("racing-command", Clock::now());
    require(engine.starts.size() == 2, "接管抢在替换完成前发生时仍启动了新指令");
    takeover(current_execution, "Stabilized", "Mission");
    takeover(current_execution, "Posctl", "Stabilized");
    const auto all_takeovers = communication.alerts_of("manual_takeover");
    require(engine.takeover_aborts == 2 && all_takeovers.size() == 2 && communication.states.size() == 1 &&
                all_takeovers.back().detail.find("previous=Mission value=Stabilized") != std::string::npos &&
                all_takeovers.back().detail.find("停止自动控制") != std::string::npos &&
                all_takeovers.back().detail.find("当前指令已中止") != std::string::npos &&
                all_takeovers.back().detail.find("commandId=new-command") != std::string::npos,
            "独立指令的接管告警错误");
    require(logs.takeover_count() == 2 &&
                logs.text().find(all_takeovers.back().detail) != std::string::npos,
            "独立指令应只记录一次与告警一致的接管操作日志，迟到事件不得重复记录");

    expect_lifecycle(communication, false, "new-command", "Aborted", "人工接管");
    send_task("task-2");
    require(engine.starts.size() == 3 && scheduler.current_task_state().taskId == "task-2",
            "完成两次接管后未正常启动新任务");
}

void task_scheduler_arbitrates_self_check() {
    using common::CommandType;
    using common::TaskStatus;
    core::AppConfig config;
    core::EventBus bus;
    TestEngine engine;
    TestCommunication communication;
    task::TaskScheduler scheduler(bus, config, &engine);
    scheduler.set_communication(communication);
    require(scheduler.start(), "任务调度器启动失败");

    auto send_task = [&](const std::string& id) {
        common::TaskInfo request;
        request.taskId = id;
        request.taskCode = common::TaskCode::AntiUav;
        request.taskAction = common::TaskAction::Start;
        bus.publish(communication::events::kTaskInfoReceived,
                    communication::ReceivedControl<common::TaskInfo>{request, Clock::now()});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待任务派发空闲超时: " + id);
    };
    auto send_command = [&](const std::string& id, CommandType type) {
        common::Command request;
        request.commandId = id;
        request.type = type;
        bus.publish(communication::events::kCommandReceived,
                    communication::ReceivedControl<common::Command>{request, Clock::now()});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待指令派发空闲超时: " + id);
    };
    auto finish = [&](std::uint64_t id, TaskStatus status, const std::string& detail = {}) {
        bus.publish(task::events::kEngineResult, task::TaskEngineResult{id, status, detail});
    };
    auto expect_result = [&](std::size_t count, const std::string& id, bool success, const std::string& detail) {
        const auto& results = communication.self_check_results;
        require(results.size() == count, "自检结果应只上报一次");
        const auto& result = results.back();
        require(result.commandId == id && result.success == success && result.detail.find(detail) != std::string::npos,
                "自检结果的 commandId、状态或原因错误");
    };

    send_task("task-active");
    const auto aborts_before_rejection = engine.aborts;
    send_command("check-busy", CommandType::SelfCheck);
    require(engine.starts.size() == 1 && engine.aborts == aborts_before_rejection &&
                scheduler.current_task_state().taskId == "task-active",
            "自检打断了当前任务");
    expect_result(1, "check-busy", false, "正在执行");
    finish(engine.starts.back(), TaskStatus::Completed);

    send_command("check-pass", CommandType::SelfCheck);
    const auto pass_execution = engine.starts.back();
    const auto aborts_before_conflict = engine.aborts;
    send_command("check-concurrent", CommandType::SelfCheck);
    send_command("takeoff-concurrent", CommandType::Takeoff);
    send_task("task-concurrent");
    require(engine.starts.size() == 2 && engine.aborts == aborts_before_conflict &&
                engine.commands.back() == CommandType::SelfCheck &&
                scheduler.current_task_state().status == TaskStatus::None,
            "自检期间启动了其他自动控制，或错误上报了任务状态");
    expect_result(2, "check-concurrent", false, "正在执行");
    finish(pass_execution, TaskStatus::Completed);
    finish(pass_execution, TaskStatus::Failed, "旧执行的迟到结果");
    expect_result(3, "check-pass", true, "恢复上锁");

    send_command("check-failed", CommandType::SelfCheck);
    finish(engine.starts.back(), TaskStatus::Failed, "PX4 拒绝解锁");
    expect_result(4, "check-failed", false, "PX4 拒绝解锁");

    engine.self_check_start_error = "自检行为树创建失败";
    send_command("check-not-started", CommandType::SelfCheck);
    expect_result(5, "check-not-started", false, engine.self_check_start_error);
    engine.self_check_start_error.clear();

    send_command("check-replaced", CommandType::SelfCheck);
    auto old_execution = engine.starts.back();
    send_command("disarm-priority", CommandType::Disarm);
    require(engine.starts.back() != old_execution && engine.commands.back() == CommandType::Disarm,
            "显式 Disarm 未抢占自检");
    finish(old_execution, TaskStatus::Completed);
    expect_result(6, "check-replaced", false, "Disarm 指令中止，未确认恢复上锁");
    finish(engine.starts.back(), TaskStatus::Completed);

    send_command("check-stopped", CommandType::SelfCheck);
    old_execution = engine.starts.back();
    send_command("stop-motor-priority", CommandType::StopMotor);
    require(engine.starts.back() != old_execution && engine.commands.back() == CommandType::StopMotor,
            "显式 StopMotor 未抢占自检");
    finish(old_execution, TaskStatus::Completed);
    expect_result(7, "check-stopped", false, "StopMotor 指令中止，未确认恢复上锁");
    finish(engine.starts.back(), TaskStatus::Completed);

    send_command("check-takeover", CommandType::SelfCheck);
    old_execution = engine.starts.back();
    engine.gate_open = false;
    const flight_control::ManualTakeoverEvent takeover{old_execution, "Stabilized", "Hold"};
    bus.publish(flight_control::events::kManualTakeover, takeover);
    bus.publish(flight_control::events::kManualTakeover, takeover);
    finish(old_execution, TaskStatus::Completed);
    expect_result(8, "check-takeover", false, "Stabilized，自检中止，未确认恢复上锁");
    require(engine.takeover_aborts == 1 && communication.alerts_of("manual_takeover").size() == 1,
            "自检被人工接管时未保留接管告警，或重复中止");
    const auto self_check_ends = communication.alerts_of("command_finished");
    require(!self_check_ends.empty() &&
                self_check_ends.back().detail.find("commandId=check-takeover") != std::string::npos &&
                self_check_ends.back().detail.find("status=Aborted") != std::string::npos,
            "自检接管没有上报对应指令的单次中止结果");

    expect_lifecycle(communication, false, "check-pass", "Completed", "已确认解锁并恢复上锁");
    expect_lifecycle(communication, false, "check-failed", "Failed", "PX4 拒绝解锁");
    expect_lifecycle(communication, false, "check-not-started", "Failed", "自检行为树创建失败");
    expect_lifecycle(communication, false, "check-replaced", "Aborted", "Disarm 指令中止，未确认恢复上锁");
    expect_lifecycle(communication, false, "check-stopped", "Aborted", "StopMotor 指令中止，未确认恢复上锁");
    expect_lifecycle(communication, false, "check-takeover", "Aborted", "自检中止，未确认恢复上锁");
    for (const std::string id : {"check-busy", "check-concurrent"}) {
        std::size_t starts = 0;
        std::size_t rejections = 0;
        for (const auto& alert : communication.alerts) {
            if (alert.type == "command_started" && alert.detail.find("commandId=" + id + " ") != std::string::npos) {
                ++starts;
            }
            if (alert.type == "command_finished" &&
                alert.detail.find("指令未开始：commandId=" + id + " ") == 0) {
                ++rejections;
            }
        }
        require(starts == 0 && rejections == 1, "被拒绝的自检不应伪报开始，结果摘要只能上报一次");
    }
    send_task("task-after-check");
    require(scheduler.current_task_state().taskId == "task-after-check", "自检中止后不能启动新任务");
}

void task_scheduler_reports_task_failure_once() {
    core::AppConfig config;
    core::EventBus bus;
    TestEngine engine;
    TestCommunication communication;
    task::TaskScheduler scheduler(bus, config, &engine);
    scheduler.set_communication(communication);
    require(scheduler.start(), "任务调度器启动失败");

    auto send_task = [&](const std::string& task_id) {
        const common::TaskInfo request{task_id, common::TaskCode::AntiUav, "target", common::TaskAction::Start};
        bus.publish(communication::events::kTaskInfoReceived,
                    communication::ReceivedControl<common::TaskInfo>{request, Clock::now()});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待任务派发空闲超时: " + task_id);
    };

    send_task("task-failed");
    require(engine.starts.size() == 1, "未启动待验证的任务");
    const auto failed_execution = engine.starts.back();
    bus.publish(task::events::kExecutionProgress, task::TaskProgress{failed_execution, "AntiUav", "Midcourse"});
    const task::TaskEngineResult failure{failed_execution, common::TaskStatus::Failed, "中制导配置校验失败"};
    bus.publish(task::events::kEngineResult, failure);
    bus.publish(task::events::kEngineResult, failure);
    require(communication.states.size() == 1 && communication.states.back().taskId == "task-failed" &&
                communication.states.back().status == common::TaskStatus::Failed &&
                communication.states.back().currentBehaviorTree == "AntiUav" &&
                communication.states.back().currentNode == "Midcourse" &&
                scheduler.current_task_state().status == common::TaskStatus::None,
            "中制导失败后应上报一次完整的任务失败状态并恢复空闲");

    send_task("task-next");
    bus.publish(task::events::kEngineResult, failure);
    require(communication.states.size() == 1 && scheduler.current_task_state().taskId == "task-next" &&
                scheduler.current_task_state().status == common::TaskStatus::InProgress,
            "迟到的任务失败结果影响了新任务");

    engine.task_start_error = "AntiUav 行为树创建失败";
    send_task("task-not-started");
    require(communication.states.size() == 3 && communication.states[1].taskId == "task-next" &&
                communication.states[1].status == common::TaskStatus::Aborted &&
                communication.states.back().taskId == "task-not-started" &&
                communication.states.back().status == common::TaskStatus::Failed &&
                scheduler.current_task_state().status == common::TaskStatus::None,
            "任务启动失败时未上报任务失败状态并恢复空闲");
}


void task_scheduler_reports_complete_lifecycles() {
    using common::CommandType;
    using common::TaskStatus;
    core::AppConfig config;
    core::EventBus bus;
    TestEngine engine;
    TestCommunication communication;
    task::TaskScheduler scheduler(bus, config, &engine);
    scheduler.set_communication(communication);
    require(scheduler.start(), "任务调度器启动失败");
    auto send_task = [&](const std::string& id, common::TaskAction action = common::TaskAction::Start) {
        const common::TaskInfo request{id, common::TaskCode::AntiUav, "target-1", action};
        bus.publish(communication::events::kTaskInfoReceived,
                    communication::ReceivedControl<common::TaskInfo>{request, Clock::now()});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待任务派发空闲超时: " + id);
    };
    auto send_command = [&](const std::string& id, CommandType type) {
        common::Command command;
        command.commandId = id;
        command.type = type;
        bus.publish(communication::events::kCommandReceived,
                    communication::ReceivedControl<common::Command>{command, Clock::now()});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待指令派发空闲超时: " + id);
    };
    auto finish = [&](std::uint64_t execution, TaskStatus status, const std::string& detail = {}) {
        bus.publish(task::events::kEngineResult, task::TaskEngineResult{execution, status, detail});
    };

    send_command("route-completed", CommandType::Route);
    auto execution = engine.starts.back();
    bus.publish(task::events::kExecutionProgress, task::TaskProgress{execution, "cmd-Route", "Mission"});
    finish(execution, TaskStatus::Completed);
    finish(execution, TaskStatus::Failed, "迟到的失败结果");
    const auto route_end = expect_lifecycle(communication, false, "route-completed", "Completed", "执行完成");
    require(route_end.find("type=Route") != std::string::npos &&
                route_end.find("currentBehaviorTree=cmd-Route currentNode=Mission") != std::string::npos,
            "独立指令终态丢失类型或节点上下文");

    send_command("arm-failed", CommandType::Arm);
    execution = engine.starts.back();
    const auto failure = task::TaskEngineResult{execution, TaskStatus::Failed, "PX4 拒绝解锁：CommandDenied",
                                                 "cmd-Arm", "Arm"};
    bus.publish(task::events::kEngineResult, failure);
    bus.publish(task::events::kEngineResult, failure);
    const auto arm_end = expect_lifecycle(communication, false, "arm-failed", "Failed", "CommandDenied");
    require(arm_end.find("currentNode=Arm") != std::string::npos &&
                communication.alerts_of("command_dispatch_failed").size() == 1,
            "指令失败缺少节点或既有失败告警重复");

    send_task("task-stopped");
    const auto stopped_execution = engine.starts.back();
    send_task("task-stopped", common::TaskAction::Stop);
    finish(stopped_execution, TaskStatus::Completed);
    expect_lifecycle(communication, true, "task-stopped", "Aborted", "收到任务停止请求");
    send_task("task-replaced");
    const auto replaced_execution = engine.starts.back();
    send_task("task-new");
    finish(replaced_execution, TaskStatus::Failed, "旧执行迟到");
    expect_lifecycle(communication, true, "task-replaced", "Aborted", "被新任务替换");
    send_command("land-replacement", CommandType::Land);
    expect_lifecycle(communication, true, "task-new", "Aborted", "被新指令替换");
    send_task("task-command-replacement");
    expect_lifecycle(communication, false, "land-replacement", "Aborted", "被新任务替换");
    finish(engine.starts.back(), TaskStatus::Completed);
    expect_lifecycle(communication, true, "task-command-replacement", "Completed", "taskCode=AntiUav");

    engine.command_start_error = "指令行为树创建失败";
    send_command("dispatch-rejected", CommandType::Takeoff);
    expect_lifecycle(communication, false, "dispatch-rejected", "Failed", "指令行为树创建失败");
    engine.command_start_error.clear();
    engine.task_start_error = "AntiUav 行为树创建失败";
    send_task("task-dispatch-rejected");
    expect_lifecycle(communication, true, "task-dispatch-rejected", "Failed", "AntiUav 行为树创建失败");
    require(scheduler.current_task_state().status == TaskStatus::None, "派发失败后残留调度状态");
}

void task_scheduler_handles_synchronous_results_and_abort_races() {
    using common::CommandType;
    using common::TaskStatus;
    core::AppConfig config;
    core::EventBus bus;
    TestEngine engine;
    TestCommunication communication;
    task::TaskScheduler scheduler(bus, config, &engine);
    scheduler.set_communication(communication);
    require(scheduler.start(), "任务调度器启动失败");
    auto finish = [&](std::uint64_t id, TaskStatus status) {
        bus.publish(task::events::kEngineResult, task::TaskEngineResult{id, status, "同步执行结果"});
    };
    auto send_task = [&](const std::string& id, common::TaskAction action = common::TaskAction::Start) {
        const common::TaskInfo request{id, common::TaskCode::AntiUav, "target-1", action};
        bus.publish(communication::events::kTaskInfoReceived,
                    communication::ReceivedControl<common::TaskInfo>{request, Clock::now()});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待任务派发空闲超时: " + id);
    };
    engine.task_start_hook = [&](std::uint64_t id) { finish(id, TaskStatus::Completed); };
    send_task("task-immediate");
    engine.task_start_hook = {};
    expect_lifecycle(communication, true, "task-immediate", "Completed", "同步执行结果");
    require(scheduler.current_task_state().status == TaskStatus::None, "同步任务终态后残留 Pending/InProgress");
    engine.command_start_hook = [&](std::uint64_t id) { finish(id, TaskStatus::Failed); };
    common::Command command;
    command.commandId = "command-immediate";
    command.type = CommandType::Arm;
    bus.publish(communication::events::kCommandReceived,
                communication::ReceivedControl<common::Command>{command, Clock::now()});
    require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待同步指令派发空闲超时");
    engine.command_start_hook = {};
    expect_lifecycle(communication, false, "command-immediate", "Failed", "同步执行结果");

    send_task("task-finish-before-replace");
    auto previous = engine.starts.back();
    engine.abort_hook = [&]() { finish(previous, TaskStatus::Completed); };
    send_task("task-finish-before-stop");
    expect_lifecycle(communication, true, "task-finish-before-replace", "Completed", "同步执行结果");
    previous = engine.starts.back();
    engine.abort_hook = [&]() { finish(previous, TaskStatus::Failed); };
    send_task("task-finish-before-stop", common::TaskAction::Stop);
    expect_lifecycle(communication, true, "task-finish-before-stop", "Failed", "同步执行结果");
    require(scheduler.current_task_state().status == TaskStatus::None, "停止与自然结果竞争后没有恢复空闲");
}

void task_scheduler_flushes_terminal_summaries() {
    CapturedLogs logs;
    core::AppConfig config;
    core::EventBus bus;
    TestEngine engine;
    TestCommunication communication;
    task::TaskScheduler scheduler(bus, config, &engine);
    scheduler.set_communication(communication);
    require(scheduler.start(), "任务调度器启动失败");

    struct Outcome {
        common::TaskStatus value;
        const char* text;
    };
    const Outcome outcomes[] = {{common::TaskStatus::Completed, "Completed"},
                                {common::TaskStatus::Failed, "Failed"},
                                {common::TaskStatus::Aborted, "Aborted"}};
    for (const std::string kind : {"task", "command", "self-check"}) {
        for (const auto& outcome : outcomes) {
            const auto id = kind + "-flush-" + outcome.text;
            if (kind == "task") {
                const common::TaskInfo request{id, common::TaskCode::AntiUav, "target", common::TaskAction::Start};
                bus.publish(communication::events::kTaskInfoReceived,
                            communication::ReceivedControl<common::TaskInfo>{request, Clock::now()});
            } else {
                common::Command request;
                request.commandId = id;
                request.type = kind == "self-check" ? common::CommandType::SelfCheck : common::CommandType::Route;
                bus.publish(communication::events::kCommandReceived,
                            communication::ReceivedControl<common::Command>{request, Clock::now()});
            }
            require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待刷盘测试派发空闲超时: " + id);
            const auto flushes_before = logs.flush_count();
            const task::TaskEngineResult result{engine.starts.back(), outcome.value, "结束摘要即时刷新测试",
                                                kind == "task" ? "AntiUav" : "cmd-test", "测试节点"};
            bus.publish(task::events::kEngineResult, result);
            require(logs.flush_count() == flushes_before + 1,
                    "任务、指令和自检的每种终态应主动刷新一次结束摘要");
            const auto summary = (kind == "task" ? "任务结束：taskId=" : "指令结束：commandId=") + id;
            const auto flushed = logs.flushed_text();
            const auto summary_at = flushed.find(summary);
            require(summary_at != std::string::npos &&
                        flushed.find("status=" + std::string(outcome.text), summary_at) != std::string::npos &&
                        flushed.find("结束摘要即时刷新测试", summary_at) != std::string::npos,
                    "显式刷新必须发生在包含执行标识、终态和原因的结束摘要之后");
            bus.publish(task::events::kEngineResult, result);
            require(logs.flush_count() == flushes_before + 1, "迟到的重复终态不应重复输出或刷新结束摘要");
        }
    }
}

void task_scheduler_cancels_cleanup_on_emergency_commands() {
    using AbortMode = task::TaskExecutionEngineApi::AbortMode;
    core::AppConfig config;
    core::EventBus bus;
    TestEngine engine;
    TestCommunication communication;
    task::TaskScheduler scheduler(bus, config, &engine);
    scheduler.set_communication(communication);
    require(scheduler.start(), "任务调度器启动失败");

    auto send_cmd = [&](const std::string& id, common::CommandType type, Clock::time_point ts = Clock::now(),
                        bool wait_idle = true) {
        common::Command cmd;
        cmd.commandId = id;
        cmd.type = type;
        bus.publish(communication::events::kCommandReceived,
                    communication::ReceivedControl<common::Command>{cmd, ts});
        if (wait_idle) {
            require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待指令派发空闲超时: " + id);
        }
    };
    auto send_task = [&](const std::string& id, common::TaskAction action) {
        const common::TaskInfo task{id, common::TaskCode::AntiUav, "target-1", action};
        bus.publish(communication::events::kTaskInfoReceived,
                    communication::ReceivedControl<common::TaskInfo>{task, Clock::now()});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待任务派发空闲超时: " + id);
    };

    // 1) 普通指令与任务映射准确的 AbortMode
    send_cmd("cmd-hover", common::CommandType::Hover);
    require(engine.cleanup_cancels == 0 && engine.abort_modes.back() == AbortMode::Normal,
            "普通 Hover 指令不应触发紧急清理打断，应使用 Normal 模式");

    send_task("task-replace-hover", common::TaskAction::Start);
    require(engine.abort_modes.back() == AbortMode::HoldNonOffboard,
            "新任务替换旧执行必须使用 HoldNonOffboard 模式");

    send_task("task-replace-hover", common::TaskAction::Stop);
    require(engine.abort_modes.back() == AbortMode::HoldNonOffboard,
            "TaskInfo(Stop) 必须使用 HoldNonOffboard 模式");

    // 2) StopMotor/Disarm 在 CheckingHold/Takeover 门控关闭及接管旧时间戳下依然强制第一优先级抢占
    send_task("task-under-gate", common::TaskAction::Start);
    const auto old_exec = engine.starts.back();
    const auto before_takeover = Clock::now();
    engine.gate_open = false;
    send_cmd("cmd-route-blocked", common::CommandType::Route);
    require(engine.commands.back() != common::CommandType::Route, "门控关闭时普通指令应被忽略");

    send_cmd("cmd-stop-motor-gate", common::CommandType::StopMotor);
    require(engine.cleanup_cancels == 1 && engine.emergency_aborts == 1 &&
                engine.abort_modes.back() == AbortMode::Emergency &&
                engine.commands.back() == common::CommandType::StopMotor,
            "门控关闭时 StopMotor 必须强制抢占成功");

    // 触发一次真实接管并记录 last_takeover_finished_at_，验证旧时间戳的 Disarm 仍不被忽略
    const auto exec_for_takeover = engine.starts.back();
    engine.gate_open = false;
    bus.publish(flight_control::events::kManualTakeover,
                flight_control::ManualTakeoverEvent{exec_for_takeover, "Stabilized", "Offboard"});
    send_cmd("cmd-disarm-old-ts", common::CommandType::Disarm, before_takeover);
    require(engine.cleanup_cancels == 2 && engine.emergency_aborts == 2 &&
                engine.commands.back() == common::CommandType::Disarm,
            "接管清理后即使时间戳早于接管结束，Disarm 仍必须第一优先级执行");
    static_cast<void>(old_exec);

    // 3) 并发场景：普通 Hover 阻塞在 abort() 清理中，紧急 StopMotor 到来打断清理后，Hover 必须放弃启动，不覆盖 StopMotor
    std::mutex race_mutex;
    std::condition_variable race_cv;
    bool entered_abort = false;
    bool unblock_abort = false;
    engine.abort_hook = [&]() {
        std::unique_lock<std::mutex> lock(race_mutex);
        entered_abort = true;
        race_cv.notify_all();
        race_cv.wait(lock, [&]() { return unblock_abort; });
    };
    engine.cancel_cleanup_hook = [&]() {
        std::lock_guard<std::mutex> lock(race_mutex);
        unblock_abort = true;
        race_cv.notify_all();
    };
    send_cmd("cmd-hover-preempted", common::CommandType::Hover, Clock::now(), false);
    {
        std::unique_lock<std::mutex> lock(race_mutex);
        race_cv.wait(lock, [&]() { return entered_abort; });
    }
    send_cmd("cmd-stop-motor-preempt", common::CommandType::StopMotor);
    engine.cancel_cleanup_hook = {};
    require(engine.commands.back() == common::CommandType::StopMotor,
            "被紧急指令打断的普通指令必须放弃启动，最终生效必须为 StopMotor");
}

void task_scheduler_handles_rc_smooth_takeover_and_races() {
    using AbortMode = task::TaskExecutionEngineApi::AbortMode;
    core::AppConfig config;
    core::EventBus bus;
    TestEngine engine;
    TestCommunication communication;
    task::TaskScheduler scheduler(bus, config, &engine);
    scheduler.set_communication(communication);
    require(scheduler.start(), "任务调度器启动失败");

    auto send_task = [&](const std::string& id, Clock::time_point ts = Clock::now()) {
        const common::TaskInfo task{id, common::TaskCode::AntiUav, "target-1", common::TaskAction::Start};
        bus.publish(communication::events::kTaskInfoReceived,
                    communication::ReceivedControl<common::TaskInfo>{task, ts});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待任务派发空闲超时: " + id);
    };
    auto send_cmd = [&](const std::string& id, common::CommandType type, Clock::time_point ts = Clock::now()) {
        common::Command cmd;
        cmd.commandId = id;
        cmd.type = type;
        bus.publish(communication::events::kCommandReceived,
                    communication::ReceivedControl<common::Command>{cmd, ts});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "等待指令派发空闲超时: " + id);
    };
    auto send_rc_takeover = [&](const std::string& mode, std::uint16_t pwm = 1000,
                                Clock::time_point ts = Clock::now()) {
        bus.publish(flight_control::events::kRcSmoothTakeover,
                    flight_control::RcSmoothTakeoverEvent{7, pwm, mode, ts});
    };

    // 1) 空闲态忽略 RC7 触发
    send_rc_takeover("Posctl");
    require(engine.abort_modes.empty() && communication.alerts_of("manual_takeover").empty(),
            "无活跃任务时应忽略遥控器平滑接管事件");

    // 2) 活跃 AntiUav 任务收到 RC7 触发：走 AbortMode::RcSmoothTakeover，上报 manual_takeover 与 Aborted，并拦截旧时间戳任务
    send_task("task-rc-1");
    const auto ts_before_rc_finish = Clock::now();
    send_rc_takeover("Offboard", 1020);
    require(!engine.abort_modes.empty() && engine.abort_modes.back() == AbortMode::RcSmoothTakeover,
            "活跃任务收到 RC7 触发必须走 AbortMode::RcSmoothTakeover");
    const auto takeovers_1 = communication.alerts_of("manual_takeover");
    require(takeovers_1.size() == 1 && takeovers_1.back().detail.find("channel=7") != std::string::npos &&
                takeovers_1.back().detail.find("1->0") != std::string::npos &&
                takeovers_1.back().detail.find("taskId=task-rc-1") != std::string::npos,
            "遥控器平滑接管告警内容不完整");
    require(communication.states.size() == 1 && communication.states.back().status == common::TaskStatus::Aborted &&
                scheduler.current_task_state().status == common::TaskStatus::None,
            "遥控器平滑接管后任务应上报 Aborted 并恢复空闲");
    send_task("task-queued-stale", ts_before_rc_finish);
    require(engine.starts.size() == 1, "平滑接管清理完成前排队的旧任务不得抢跑启动");

    // 3) SelfCheck 收到 RC7 触发：中止并上报 SelfCheckResult(false)
    send_cmd("check-rc-1", common::CommandType::SelfCheck);
    send_rc_takeover("Posctl", 1000);
    require(engine.abort_modes.back() == AbortMode::RcSmoothTakeover &&
                communication.self_check_results.size() == 1 && !communication.self_check_results.back().success,
            "自检收到 RC7 触发应中止并上报失败结果");

    // 4) StopMotor / Disarm 急停指令严禁被 RC7 中止
    send_cmd("kill-rc-guard", common::CommandType::StopMotor);
    const auto abort_count_before_guard = engine.abort_modes.size();
    send_rc_takeover("Offboard", 1000);
    require(engine.abort_modes.size() == abort_count_before_guard, "StopMotor 期间严禁被 RC7 中止");
    bus.publish(task::events::kEngineResult,
                task::TaskEngineResult{engine.starts.back(), common::TaskStatus::Completed, "停桨完成"});

    // 5) 并发竞态：RC7 平滑清理期间飞手切模式开关硬接管（abort 返回 false），RC7 必须让位给 on_manual_takeover
    send_task("task-rc-vs-hard");
    const auto exec_hard = engine.starts.back();
    engine.takeover_during_abort = true;
    const auto alerts_before_hard = communication.alerts_of("manual_takeover").size();
    send_rc_takeover("Offboard", 1000);
    require(communication.alerts_of("manual_takeover").size() == alerts_before_hard,
            "RC7 平滑期间被硬接管抢占时不得抢先上报软接管告警");
    bus.publish(flight_control::events::kManualTakeover,
                flight_control::ManualTakeoverEvent{exec_hard, "Altctl", "Offboard"});
    require(communication.alerts_of("manual_takeover").size() == alerts_before_hard + 1 &&
                communication.alerts_of("manual_takeover").back().detail.find("value=Altctl") != std::string::npos,
            "让位后应由 on_manual_takeover 完整上报硬接管并解除门控");

    // 6) 并发竞态：RC7 平滑清理阻塞期间地面站下发 StopMotor，必须立即 cancel_cleanup 打断并执行 StopMotor
    send_task("task-rc-vs-kill");
    std::mutex race_mutex;
    std::condition_variable race_cv;
    bool entered_rc_abort = false;
    bool unblock_rc_abort = false;
    engine.abort_hook = [&]() {
        std::unique_lock<std::mutex> lock(race_mutex);
        entered_rc_abort = true;
        race_cv.notify_all();
        race_cv.wait(lock, [&]() { return unblock_rc_abort; });
    };
    engine.cancel_cleanup_hook = [&]() {
        std::lock_guard<std::mutex> lock(race_mutex);
        unblock_rc_abort = true;
        race_cv.notify_all();
    };
    std::thread rc_thread([&]() { send_rc_takeover("Offboard", 1000); });
    {
        std::unique_lock<std::mutex> lock(race_mutex);
        race_cv.wait(lock, [&]() { return entered_rc_abort; });
    }
    send_cmd("kill-preempt-rc", common::CommandType::StopMotor);
    rc_thread.join();
    engine.cancel_cleanup_hook = {};
    require(engine.commands.back() == common::CommandType::StopMotor,
            "StopMotor 必须立即打断在途 RC7 平滑清理并执行停桨");
}

}  // namespace

int main() {
    try {
        task_scheduler_reports_takeover_once();
        task_scheduler_arbitrates_self_check();
        task_scheduler_reports_task_failure_once();
        task_scheduler_reports_complete_lifecycles();
        task_scheduler_handles_synchronous_results_and_abort_races();
        task_scheduler_flushes_terminal_summaries();
        task_scheduler_cancels_cleanup_on_emergency_commands();
        task_scheduler_handles_rc_smooth_takeover_and_races();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

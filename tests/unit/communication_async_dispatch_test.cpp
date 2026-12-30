#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "camera/camera_control_api.h"
#include "communication/communication_events.h"
#include "communication/communication_module.h"
#include "communication/serialization.h"
#include "communication/zenoh_transport.h"
#include "core/config.h"
#include "core/event_bus.h"
#include "state/state_store.h"
#include "task/task_execution_engine_api.h"
#include "task/task_scheduler.h"

namespace {

using namespace plane;
using Clock = std::chrono::steady_clock;

void require(bool condition, const std::string& detail) {
    if (!condition) {
        throw std::runtime_error(detail);
    }
}

std::uint16_t available_port() {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    require(fd >= 0, "socket 创建失败");
    int reuse = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = ::htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    require(::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0, "bind 失败");
    socklen_t len = sizeof(addr);
    require(::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len) == 0, "getsockname 失败");
    const std::uint16_t port = ::ntohs(addr.sin_port);
    ::close(fd);
    return port;
}

class FakeCamera final : public camera::CameraControlApi {
   public:
    mutable std::mutex mutex;
    std::condition_variable cv;
    int pod_command_count = 0;

    void submit_command(const common::PodCommand&, Clock::time_point) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++pod_command_count;
        cv.notify_all();
    }
    void set_task_auto_lock_enabled(bool) override {}
    std::optional<common::PodState> pod_state() const override {
        common::PodState state;
        state.planeId = "uav1";
        state.model = "aisheng-d65";
        state.seekerType = common::SeekerType::TwoAxisGimbal;
        state.connected = true;
        return state;
    }
    camera::PodOpticalState optical_state() const override { return {}; }
    bool tracking_valid() const override { return false; }
};

class BlockingTestEngine final : public task::TaskExecutionEngineApi {
   public:
    mutable std::mutex mutex;
    std::condition_variable cv;

    int slow_abort_ms = 0;
    bool throw_on_next_start = false;
    bool in_slow_abort = false;
    bool cancel_requested = false;
    int cancel_cleanup_calls = 0;
    std::vector<std::string> started_tasks;
    std::vector<std::pair<std::string, common::CommandType>> started_commands;
    std::vector<AbortMode> abort_modes;

    bool start(std::uint64_t, const common::TaskInfo& task, std::string&) override {
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (throw_on_next_start) {
                throw_on_next_start = false;
                throw std::runtime_error("模拟启动异常");
            }
            started_tasks.push_back(task.taskId);
        }
        cv.notify_all();
        return true;
    }

    bool start_command(std::uint64_t, const common::Command& command, std::string&) override {
        {
            std::lock_guard<std::mutex> lock(mutex);
            started_commands.emplace_back(command.commandId, command.type);
        }
        cv.notify_all();
        return true;
    }

    bool abort(bool acknowledge_takeover) override {
        return abort_with_mode(acknowledge_takeover ? AbortMode::Takeover : AbortMode::Normal);
    }

    bool abort_with_mode(AbortMode mode) override {
        std::unique_lock<std::mutex> lock(mutex);
        abort_modes.push_back(mode);
        if (mode == AbortMode::Emergency || slow_abort_ms <= 0) {
            cancel_requested = false;
            cv.notify_all();
            return true;
        }
        in_slow_abort = true;
        cancel_requested = false;
        cv.notify_all();
        cv.wait_for(lock, std::chrono::milliseconds(slow_abort_ms), [this]() { return cancel_requested; });
        in_slow_abort = false;
        cancel_requested = false;
        cv.notify_all();
        return true;
    }

    void cancel_cleanup() override {
        {
            std::lock_guard<std::mutex> lock(mutex);
            ++cancel_cleanup_calls;
            cancel_requested = true;
        }
        cv.notify_all();
    }

    bool control_can_advance() const override { return true; }

    bool wait_until(const std::function<bool()>& pred, int timeout_ms = 3000) {
        std::unique_lock<std::mutex> lock(mutex);
        return cv.wait_for(lock, std::chrono::milliseconds(timeout_ms), pred);
    }
};

struct LoopbackHarness {
    std::filesystem::path zenoh_cfg_path;
    core::AppConfig config;
    core::EventBus bus;
    state::StateStore store;
    FakeCamera camera;
    BlockingTestEngine engine;
    task::TaskScheduler scheduler;
    communication::CommunicationModule comm;
    communication::ZenohTransport gcs;

    std::mutex mutex;
    std::condition_variable cv;
    std::vector<std::string> acks;
    std::vector<std::string> task_state_payloads;
    std::vector<common::SelfCheckResult> self_check_results;
    std::vector<std::string> alert_payloads;
    int vehicle_state_count = 0;
    int pod_state_count = 0;
    int gcs_target_count = 0;

    LoopbackHarness()
        : config(make_config(zenoh_cfg_path)),
          store(bus, config),
          scheduler(bus, config, &engine),
          comm(bus, config, store, scheduler, &camera) {
        scheduler.set_communication(comm);
        bus.subscribe<common::GcsTarget>(communication::events::kGcsTargetReceived, [&](const common::GcsTarget&) {
            std::lock_guard<std::mutex> lock(mutex);
            ++gcs_target_count;
            cv.notify_all();
        });
    }

    ~LoopbackHarness() {
        comm.stop();
        scheduler.stop();
        store.stop();
        gcs.close();
        std::error_code ec;
        if (!zenoh_cfg_path.empty()) {
            std::filesystem::remove(zenoh_cfg_path, ec);
        }
    }

    static core::AppConfig make_config(std::filesystem::path& cfg_path) {
        cfg_path = std::filesystem::temp_directory_path() /
                   ("comm-async-dispatch-zenoh-" + std::to_string(::getpid()) + "-" +
                    std::to_string(available_port()) + ".json5");
        {
            std::ofstream out(cfg_path);
            out << "{ mode: \"peer\", scouting: { multicast: { enabled: false }, gossip: { enabled: false } } }\n";
        }
        core::AppConfig cfg;
        cfg.plane_id = "uav1";
        cfg.board_ip = "127.0.0.1";
        cfg.state_report_period_ms = 100;
        cfg.pod_state_report_hz = 5;
        cfg.comm_rx_queue_max = 128;
        cfg.zenoh_config_file = cfg_path.string();
        cfg.zenoh_listen = "tcp/127.0.0.1:" + std::to_string(available_port());
        cfg.zenoh_connect = "tcp/127.0.0.1:" + std::to_string(available_port());
        return cfg;
    }

    void start_all() {
        communication::ZenohEndpoints gcs_ep;
        gcs_ep.config_file = config.zenoh_config_file;
        gcs_ep.listen = config.zenoh_connect;
        std::string error;
        require(gcs.open(gcs_ep, error), "GCS Zenoh 打开失败: " + error);
        require(gcs.subscribe(
                    std::string(common::topic_sendToAll),
                    [&](const std::string& wire) {
                        common::Message env;
                        std::string err;
                        if (!communication::decode_envelope(wire, env, err)) return;
                        if (env.type == common::MessageType::VehicleState && env.senderId == config.plane_id) {
                            std::lock_guard<std::mutex> lock(mutex);
                            ++vehicle_state_count;
                            cv.notify_all();
                        }
                    },
                    error),
                "GCS 订阅 sendToAll 失败: " + error);
        require(gcs.subscribe(
                    std::string(common::topic_sendToStation),
                    [&](const std::string& wire) {
                        common::Message env;
                        std::string err;
                        if (!communication::decode_envelope(wire, env, err)) return;
                        std::lock_guard<std::mutex> lock(mutex);
                        if (env.type == common::MessageType::Ack) {
                            common::Ack ack;
                            if (communication::from_payload(env.payload, ack, err)) {
                                acks.push_back(ack.ackId);
                            }
                        } else if (env.type == common::MessageType::VehicleState) {
                            ++vehicle_state_count;
                        } else if (env.type == common::MessageType::PodState) {
                            ++pod_state_count;
                        } else if (env.type == common::MessageType::TaskState) {
                            task_state_payloads.push_back(env.payload);
                        } else if (env.type == common::MessageType::SelfCheckResult) {
                            common::SelfCheckResult res;
                            if (communication::from_payload(env.payload, res, err)) {
                                self_check_results.push_back(res);
                            }
                        } else if (env.type == common::MessageType::Alert) {
                            alert_payloads.push_back(env.payload);
                        }
                        cv.notify_all();
                    },
                    error),
                "GCS 订阅 sendToStation 失败: " + error);
        require(store.init() && store.start(), "StateStore 启动失败");
        require(scheduler.init() && scheduler.start(), "TaskScheduler 启动失败");
        require(comm.init() && comm.start(), "CommunicationModule 启动失败");
        // 等待链路连通并收到首份状态上报
        std::unique_lock<std::mutex> lock(mutex);
        require(cv.wait_for(lock, std::chrono::seconds(4), [&]() { return vehicle_state_count >= 1; }),
                "等待首份 VehicleState 超时");
    }

    std::int64_t send_wire_and_wait_ack(const common::Message& msg, const std::string& topic = "") {
        std::string wire;
        std::string error;
        require(communication::encode_envelope(msg, wire, error), "编码失败: " + error);
        std::size_t before = 0;
        {
            std::lock_guard<std::mutex> lock(mutex);
            before = acks.size();
        }
        const auto t0 = Clock::now();
        const std::string target_topic = topic.empty() ? ("sendToPlane/" + config.plane_id) : topic;
        require(gcs.put(target_topic, wire, error), "发送失败: " + error);
        std::unique_lock<std::mutex> lock(mutex);
        require(cv.wait_for(lock, std::chrono::seconds(2), [&]() {
                    for (std::size_t i = before; i < acks.size(); ++i) {
                        if (acks[i] == msg.messageId) return true;
                    }
                    return false;
                }),
                "等待 Ack 超时: msgId=" + msg.messageId);
        return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    }

    void send_raw_wire(const common::Message& msg, const std::string& topic) {
        std::string wire;
        std::string error;
        require(communication::encode_envelope(msg, wire, error), "编码失败: " + error);
        require(gcs.put(topic, wire, error), "发送失败: " + error);
    }
};

// U1: 慢清理期间提前 Ack，且 VehicleState/PodState/Alert/PodCommand/GcsTarget 均不被阻塞
void test_u1_early_ack_and_unblocked_telemetry_during_slow_cleanup() {
    LoopbackHarness h;
    h.start_all();

    h.send_wire_and_wait_ack({"gcs-1", "m-start-1", common::MessageType::TaskInfo,
                              R"({"taskId":"T1","taskCode":"AntiUav","taskAction":"Start"})"});
    require(h.engine.wait_until([&]() { return h.engine.started_tasks.size() == 1; }), "T1 未启动");

    // 开启 1500 ms 慢清理阻塞
    {
        std::lock_guard<std::mutex> lock(h.engine.mutex);
        h.engine.slow_abort_ms = 1500;
    }
    const auto ack_ms = h.send_wire_and_wait_ack(
        {"gcs-1", "m-stop-1", common::MessageType::TaskInfo,
         R"({"taskId":"T1","taskCode":"AntiUav","taskAction":"Stop"})"});
    require(ack_ms < 250, "慢清理期间 TaskInfo(Stop) Ack 被阻塞: ack_ms=" + std::to_string(ack_ms));
    require(h.engine.wait_until([&]() { return h.engine.in_slow_abort; }, 1000), "未进入慢清理窗口");

    // 在 1500 ms 清理窗口内：验证 VehicleState、PodState、PodCommand、GcsTarget 均不被阻塞
    int vs_before = 0;
    int ps_before = 0;
    {
        std::lock_guard<std::mutex> lock(h.mutex);
        vs_before = h.vehicle_state_count;
        ps_before = h.pod_state_count;
    }
    const auto pod_ack_ms = h.send_wire_and_wait_ack(
        {"gcs-1", "m-pod-1", common::MessageType::PodCommand, R"({"type":"ZeroYaw"})"});
    require(pod_ack_ms < 250, "慢清理期间 PodCommand Ack 被阻塞: ack_ms=" + std::to_string(pod_ack_ms));
    {
        std::unique_lock<std::mutex> lock(h.camera.mutex);
        require(h.camera.cv.wait_for(lock, std::chrono::milliseconds(300), [&]() { return h.camera.pod_command_count == 1; }),
                "慢清理期间 PodCommand 未送达吊舱模块");
    }
    h.send_raw_wire(
        {"gcs-1", "m-tgt-1", common::MessageType::GcsTarget,
         R"({"trackId":"trk1","timestamp_ms":1700000001000,"geoPos":{"latitude":31.9,"longitude":118.6,"height":50.0,"altitude":100.0}})"},
        std::string(common::topic_sendToAll));
    {
        std::unique_lock<std::mutex> lock(h.mutex);
        require(h.cv.wait_for(lock, std::chrono::milliseconds(400), [&]() { return h.gcs_target_count >= 1; }),
                "慢清理期间 GcsTarget 未送达");
        require(h.cv.wait_for(lock, std::chrono::milliseconds(700), [&]() {
                    return (h.vehicle_state_count - vs_before) >= 3 && (h.pod_state_count - ps_before) >= 2;
                }),
                "慢清理期间 VehicleState/PodState 上报断流");
    }
    require(h.engine.in_slow_abort, "遥测与 PodCommand 验证完成前慢清理不应已结束");
    require(h.scheduler.wait_idle_for(std::chrono::seconds(3)), "慢清理结束后调度器未恢复空闲");
}

// U2: 急停直通穿透 + 彻底阻断队列滞留旧普通指令复活（红线 #11）
void test_u2_emergency_preempts_and_evicts_stale_pending_controls() {
    LoopbackHarness h;
    h.start_all();

    h.send_wire_and_wait_ack({"gcs-1", "m-u2-t1", common::MessageType::TaskInfo,
                              R"({"taskId":"T1","taskCode":"AntiUav","taskAction":"Start"})"});
    require(h.engine.wait_until([&]() { return h.engine.started_tasks.size() == 1; }), "T1 未启动");

    {
        std::lock_guard<std::mutex> lock(h.engine.mutex);
        h.engine.slow_abort_ms = 4000;
    }
    h.send_wire_and_wait_ack({"gcs-1", "m-u2-stop1", common::MessageType::TaskInfo,
                              R"({"taskId":"T1","taskCode":"AntiUav","taskAction":"Stop"})"});
    require(h.engine.wait_until([&]() { return h.engine.in_slow_abort; }, 1000), "未进入 4 s 清理");

    // 清理窗口内入队旧 Start(T2)（随后再测 SelfCheck），再拍急停 StopMotor
    h.send_wire_and_wait_ack({"gcs-1", "m-u2-start2", common::MessageType::TaskInfo,
                              R"({"taskId":"T2","taskCode":"AntiUav","taskAction":"Start"})"});
    const auto t0 = Clock::now();
    h.send_wire_and_wait_ack({"gcs-1", "m-u2-kill", common::MessageType::Command,
                              R"({"commandId":"kill-1","type":"StopMotor"})"});
    require(h.engine.wait_until([&]() {
                return !h.engine.started_commands.empty() &&
                       h.engine.started_commands.back().second == common::CommandType::StopMotor;
            }, 500),
            "StopMotor 未在 500 ms 内打断 4 s 清理并执行");
    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    require(elapsed_ms < 400, "StopMotor 耗时过长: " + std::to_string(elapsed_ms));
    require(h.scheduler.wait_idle_for(std::chrono::seconds(2)), "急停后调度器未空闲");
    {
        std::lock_guard<std::mutex> lock(h.engine.mutex);
        require(h.engine.started_tasks.size() == 1 && h.engine.started_tasks[0] == "T1",
                "早于急停排队的旧 Start(T2) 在停桨后复活执行，违反急停红线");
    }

    // 急停之后新下发的普通指令（时间更新）可正常恢复执行
    {
        std::lock_guard<std::mutex> lock(h.engine.mutex);
        h.engine.slow_abort_ms = 0;
    }
    h.send_wire_and_wait_ack({"gcs-1", "m-u2-hover", common::MessageType::Command,
                              R"({"commandId":"hover-after-kill","type":"Hover"})"});
    require(h.engine.wait_until([&]() {
                return h.engine.started_commands.size() == 2 &&
                       h.engine.started_commands.back().first == "hover-after-kill";
            }, 1000),
            "急停完成后新下发普通指令未能正常恢复执行");

    // 再测清理期间排队 SelfCheck 被 Disarm 抢占时必须收到 SelfCheckResult(false)
    h.send_wire_and_wait_ack({"gcs-1", "m-u2-t3", common::MessageType::TaskInfo,
                              R"({"taskId":"T3","taskCode":"AntiUav","taskAction":"Start"})"});
    require(h.engine.wait_until([&]() { return h.engine.started_tasks.size() == 2; }), "T3 未启动");
    {
        std::lock_guard<std::mutex> lock(h.engine.mutex);
        h.engine.slow_abort_ms = 4000;
    }
    h.send_wire_and_wait_ack({"gcs-1", "m-u2-stop3", common::MessageType::TaskInfo,
                              R"({"taskId":"T3","taskCode":"AntiUav","taskAction":"Stop"})"});
    require(h.engine.wait_until([&]() { return h.engine.in_slow_abort; }, 1000), "未进入 T3 清理");
    h.send_wire_and_wait_ack({"gcs-1", "m-u2-sc", common::MessageType::Command,
                              R"({"commandId":"sc-evicted","type":"SelfCheck"})"});
    h.send_wire_and_wait_ack({"gcs-1", "m-u2-disarm", common::MessageType::Command,
                              R"({"commandId":"disarm-1","type":"Disarm"})"});
    require(h.engine.wait_until([&]() {
                return h.engine.started_commands.back().second == common::CommandType::Disarm;
            }, 500),
            "Disarm 未及时打断清理");
    {
        std::unique_lock<std::mutex> lock(h.mutex);
        require(h.cv.wait_for(lock, std::chrono::seconds(2), [&]() {
                    return !h.self_check_results.empty() && h.self_check_results.back().commandId == "sc-evicted" &&
                           !h.self_check_results.back().success;
                }),
                "被急停抢占的排队 SelfCheck 未上报 SelfCheckResult(false)");
    }
}

// U3 & U4: 改目标串行 Stop(T1)->Start(T2)、原地取消 Start(T2)->Stop(T2) 与连发普通指令最新覆盖
void test_u3_u4_retarget_inline_cancel_and_latest_wins() {
    LoopbackHarness h;
    h.start_all();

    // U3a: 改目标 Stop(T1) -> 立刻 Start(T2)
    h.send_wire_and_wait_ack({"gcs-1", "m-u3-t1", common::MessageType::TaskInfo,
                              R"({"taskId":"T1","taskCode":"AntiUav","taskAction":"Start"})"});
    require(h.engine.wait_until([&]() { return h.engine.started_tasks.size() == 1; }), "T1 未启动");
    {
        std::lock_guard<std::mutex> lock(h.engine.mutex);
        h.engine.slow_abort_ms = 600;
    }
    h.send_wire_and_wait_ack({"gcs-1", "m-u3-stop1", common::MessageType::TaskInfo,
                              R"({"taskId":"T1","taskCode":"AntiUav","taskAction":"Stop"})"});
    require(h.engine.wait_until([&]() { return h.engine.in_slow_abort; }, 1000), "T1 未进入清理");
    h.send_wire_and_wait_ack({"gcs-1", "m-u3-start2", common::MessageType::TaskInfo,
                              R"({"taskId":"T2","taskCode":"AntiUav","taskAction":"Start"})"});
    require(h.engine.wait_until([&]() { return h.engine.started_tasks.size() == 2 && h.engine.started_tasks.back() == "T2"; },
                                2000),
            "改目标 Stop(T1)->Start(T2) 清理后未启动 T2");

    // U3b: 清理期间 Start(T3) 后紧跟 Stop(T3) -> 原地取消，不启动 T3 且上报 Aborted
    h.send_wire_and_wait_ack({"gcs-1", "m-u3-stop2", common::MessageType::TaskInfo,
                              R"({"taskId":"T2","taskCode":"AntiUav","taskAction":"Stop"})"});
    require(h.engine.wait_until([&]() { return h.engine.in_slow_abort; }, 1000), "T2 未进入清理");
    h.send_wire_and_wait_ack({"gcs-1", "m-u3-start3", common::MessageType::TaskInfo,
                              R"({"taskId":"T3","taskCode":"AntiUav","taskAction":"Start"})"});
    h.send_wire_and_wait_ack({"gcs-1", "m-u3-stop3", common::MessageType::TaskInfo,
                              R"({"taskId":"T3","taskCode":"AntiUav","taskAction":"Stop"})"});
    require(h.scheduler.wait_idle_for(std::chrono::seconds(2)), "调度器未空闲");
    {
        std::lock_guard<std::mutex> lock(h.engine.mutex);
        require(h.engine.started_tasks.size() == 2, "原地取消的 T3 不应被启动");
    }
    {
        std::unique_lock<std::mutex> lock(h.mutex);
        require(h.cv.wait_for(lock, std::chrono::seconds(2), [&]() {
                    for (const auto& payload : h.task_state_payloads) {
                        if (payload.find("\"taskId\":\"T3\"") != std::string::npos &&
                            payload.find("\"status\":\"Aborted\"") != std::string::npos) {
                            return true;
                        }
                    }
                    return false;
                }),
                "原地取消的 T3 未上报 TaskState(Aborted)");
    }

    // U4: 清理期间连发 Hover -> Land -> RTL，最新覆盖仅执行 RTL
    h.send_wire_and_wait_ack({"gcs-1", "m-u4-t4", common::MessageType::TaskInfo,
                              R"({"taskId":"T4","taskCode":"AntiUav","taskAction":"Start"})"});
    require(h.engine.wait_until([&]() { return h.engine.started_tasks.size() == 3; }), "T4 未启动");
    h.send_wire_and_wait_ack({"gcs-1", "m-u4-stop4", common::MessageType::TaskInfo,
                              R"({"taskId":"T4","taskCode":"AntiUav","taskAction":"Stop"})"});
    require(h.engine.wait_until([&]() { return h.engine.in_slow_abort; }, 1000), "T4 未进入清理");
    h.send_wire_and_wait_ack({"gcs-1", "m-u4-c1", common::MessageType::Command,
                              R"({"commandId":"c-hover","type":"Hover"})"});
    h.send_wire_and_wait_ack({"gcs-1", "m-u4-c2", common::MessageType::Command,
                              R"({"commandId":"c-land","type":"Land"})"});
    h.send_wire_and_wait_ack({"gcs-1", "m-u4-c3", common::MessageType::Command,
                              R"({"commandId":"c-rtl","type":"RTL"})"});
    require(h.scheduler.wait_idle_for(std::chrono::seconds(2)), "U4 清理后调度器未空闲");
    {
        std::lock_guard<std::mutex> lock(h.engine.mutex);
        require(h.engine.started_commands.size() == 1 && h.engine.started_commands[0].first == "c-rtl" &&
                    h.engine.started_commands[0].second == common::CommandType::RTL,
                "清理期间连发普通指令未按最新优先覆盖，发生过时指令重放");
    }
}

// U5 & U6: 清理期间逆序停机毫秒级收敛 + 去重重传 + 异常防火墙
void test_u5_u6_fast_shutdown_dedup_and_exception_firewall() {
    LoopbackHarness h;
    h.start_all();

    // U6: 异常防火墙：首次 start 抛异常，线程不崩溃且后续控制正常执行
    {
        std::lock_guard<std::mutex> lock(h.engine.mutex);
        h.engine.throw_on_next_start = true;
    }
    h.send_wire_and_wait_ack({"gcs-1", "m-u6-throw", common::MessageType::TaskInfo,
                              R"({"taskId":"T-throw","taskCode":"AntiUav","taskAction":"Start"})"});
    require(h.scheduler.wait_idle_for(std::chrono::seconds(2)), "异常后调度器未恢复空闲");
    // 相同 messageId 重传仅补 Ack 不重复派发
    const common::Message start_ok{"gcs-1", "m-u6-ok", common::MessageType::TaskInfo,
                                   R"({"taskId":"T-ok","taskCode":"AntiUav","taskAction":"Start"})"};
    h.send_wire_and_wait_ack(start_ok);
    h.send_wire_and_wait_ack(start_ok);
    require(h.engine.wait_until([&]() { return h.engine.started_tasks.size() == 1 && h.engine.started_tasks[0] == "T-ok"; }),
            "异常防火墙后后续任务未正常执行");
    require(h.scheduler.wait_idle_for(std::chrono::seconds(2)), "调度器未空闲");
    {
        std::lock_guard<std::mutex> lock(h.engine.mutex);
        require(h.engine.started_tasks.size() == 1, "重传报文被重复执行");
    }

    // U5: 正在 4 s 清理且挂起新 Start 时按 Runtime 逆序停机（comm.stop -> scheduler.stop），须 < 500 ms 优雅收敛
    {
        std::lock_guard<std::mutex> lock(h.engine.mutex);
        h.engine.slow_abort_ms = 4000;
    }
    h.send_wire_and_wait_ack({"gcs-1", "m-u5-stop", common::MessageType::TaskInfo,
                              R"({"taskId":"T-ok","taskCode":"AntiUav","taskAction":"Stop"})"});
    require(h.engine.wait_until([&]() { return h.engine.in_slow_abort; }, 1000), "未进入 4 s 清理");
    h.send_wire_and_wait_ack({"gcs-1", "m-u5-pending", common::MessageType::TaskInfo,
                              R"({"taskId":"T-never-start","taskCode":"AntiUav","taskAction":"Start"})"});

    const auto t0 = Clock::now();
    h.comm.stop();
    const auto comm_stop_ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    h.scheduler.stop();
    const auto total_stop_ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    require(comm_stop_ms < 250, "CommunicationModule::stop() 被慢清理拖慢: " + std::to_string(comm_stop_ms));
    require(total_stop_ms < 500, "TaskScheduler::stop() 未能通过 cancel_cleanup 快速退出: " + std::to_string(total_stop_ms));
    {
        std::lock_guard<std::mutex> lock(h.engine.mutex);
        require(h.engine.started_tasks.size() == 1, "停机期间挂起的 T-never-start 不得被启动");
    }
}

}  // namespace

int main() {
    try {
        test_u1_early_ack_and_unblocked_telemetry_during_slow_cleanup();
        test_u2_emergency_preempts_and_evicts_stale_pending_controls();
        test_u3_u4_retarget_inline_cancel_and_latest_wins();
        test_u5_u6_fast_shutdown_dedup_and_exception_firewall();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

#include <arpa/inet.h>
#include <spdlog/sinks/base_sink.h>
#include <spdlog/spdlog.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "camera/camera_control_api.h"
#include "communication/communication_events.h"
#include "communication/communication_module.h"
#include "communication/plane_query.h"
#include "communication/serialization.h"
#include "core/config.h"
#include "state/state_events.h"
#include "state/state_store.h"

namespace {
void require(bool condition, const std::string& detail) {
    if (!condition) throw std::runtime_error(detail);
}

struct LogEntry {
    spdlog::level::level_enum level;
    std::string text;
};

class CaptureSink final : public spdlog::sinks::base_sink<std::mutex> {
   public:
    std::size_t count_exact(spdlog::level::level_enum level, const std::string& expected) const {
        std::lock_guard<std::mutex> lock(entries_mutex_);
        std::size_t total = 0;
        for (const auto& entry : entries_) {
            if (entry.level == level && entry.text == expected) {
                ++total;
            }
        }
        return total;
    }

   protected:
    void sink_it_(const spdlog::details::log_msg& message) override {
        std::lock_guard<std::mutex> lock(entries_mutex_);
        entries_.push_back({message.level, std::string(message.payload.data(), message.payload.size())});
    }

    void flush_() override {}

   private:
    mutable std::mutex entries_mutex_;
    std::vector<LogEntry> entries_;
};

int available_port() {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    require(fd >= 0, "socket failed");
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    int bound = bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address));
    socklen_t size = sizeof(address);
    int named = getsockname(fd, reinterpret_cast<sockaddr*>(&address), &size);
    close(fd);
    require(bound == 0 && named == 0, "bind failed");
    return ntohs(address.sin_port);
}

struct Tasks : plane::task::TaskStateProvider {
    plane::common::TaskState current_task_state() const override { return {}; }
};

class TestMidcourseProvider final : public plane::task::MidcourseStateProvider {
   public:
    void set(std::optional<plane::common::MidcourseState> state) {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = std::move(state);
    }

    std::optional<plane::common::MidcourseState> midcourse_state() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return state_;
    }

   private:
    mutable std::mutex mutex_;
    std::optional<plane::common::MidcourseState> state_;
};

class TestCamera final : public plane::camera::CameraControlApi {
   public:
    TestCamera(std::mutex& mutex, std::condition_variable& changed, plane::common::PodState state)
        : mutex_(mutex), changed_(changed), state_(std::move(state)) {}

    void submit_command(const plane::common::PodCommand& command,
                        std::chrono::steady_clock::time_point received_at) override {
        std::lock_guard<std::mutex> lock(mutex_);
        commands.push_back(command);
        received_times.push_back(received_at);
        changed_.notify_all();
    }

    void set_task_auto_lock_enabled(bool) override {}
    std::optional<plane::common::PodState> pod_state() const override { return state_; }

    std::vector<plane::common::PodCommand> commands;
    std::vector<std::chrono::steady_clock::time_point> received_times;

   private:
    std::mutex& mutex_;
    std::condition_variable& changed_;
    const plane::common::PodState state_;
};
}  // namespace

int main() {
    using namespace plane::communication;
    using plane::common::AgentInfo;
    using plane::common::AgentType;
    using plane::common::Message;
    using plane::common::MessageType;
    using plane::common::MidcourseState;
    using plane::common::TrajectoryPoint;
    using plane::common::PodCommand;
    using plane::common::PodCommandType;
    using plane::common::PodState;
    using plane::common::SelfCheckResult;
    static_assert(static_cast<int>(MessageType::VehicleState) == 7, "既有类型序号改变");
    static_assert(static_cast<int>(MessageType::AgentInfo) == 8, "AgentInfo 序号错误");
    static_assert(static_cast<int>(MessageType::MidcourseState) == 12, "MidcourseState 序号错误");
    char path[] = "/tmp/plane-agent-info-XXXXXX";
    require(mkdtemp(path) != nullptr, "temporary directory failed");
    struct Cleanup {
        const char* path;
        ~Cleanup() { std::filesystem::remove_all(path); }
    } cleanup{path};
    std::string zenoh_config = std::string(path) + "/zenoh.json5";
    {
        std::ofstream file(zenoh_config);
        file
            << R"({"mode":"peer","scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}},"listen":{"endpoints":[]}})";
    }
    const std::string config_path = std::string(path) + "/plane.ini";
    const std::string profile_path = std::string(path) + "/profile.ini";
    {
        std::ofstream file(config_path);
        file << "[deployment]\nprofile = " << profile_path << '\n'
             << "[camera]\npod_state_report_hz = 5\n"
             << "[behavior_tree]\ntree_update_rate_hz = 20\n"
             << "[midcourse]\ntarget_history_size = 20\ntarget_timeout_ms = 5000\n";
    }
    {
        std::ofstream file(profile_path);
        file << "[metadata-test]\nboard_ip = 192.168.1.100\npod_video_url = rtsp://pod/live?a=1&b=2\n"
             << "fc_url = udpout://127.0.0.1:14580\n";
    }
    plane::core::AppConfig config;
    const std::vector<std::string> local_addresses{"192.168.1.100"};
    require(plane::core::load_config(config_path, config, &local_addresses), "load config failed");
    require(config.plane_id == "metadata-test" && config.board_ip == "192.168.1.100" &&
                config.pod_video_url == "rtsp://pod/live?a=1&b=2" && config.is_sim,
            "metadata config mismatch");
    config.state_report_period_ms = 100;
    config.pod_state_report_hz = 4;
    config.zenoh_config_file = zenoh_config;

    std::string error;
    std::mutex mutex;
    std::condition_variable changed;
    std::vector<AgentInfo> pushes;
    std::vector<AgentInfo> received;
    std::unordered_map<std::string, std::size_t> station_pushes;
    std::vector<std::string> message_ids;
    std::vector<std::string> ack_ids;
    std::vector<PodState> pod_states;
    std::vector<std::chrono::steady_clock::time_point> pod_report_times;
    std::vector<MidcourseState> midcourse_states;
    std::vector<std::chrono::steady_clock::time_point> midcourse_report_times;
    std::vector<SelfCheckResult> self_check_results;
    std::vector<plane::state::GcsLinkState> gcs_links;
    int command_count = 0;
    int self_check_count = 0;
    int task_count = 0;
    bool expected_flight_command_received = false;
    bool expected_task_received = false;
    plane::common::TaskInfo latest_task_received;
    const PodState expected_pod_state{config.plane_id,
                                      "zhongke_d80",
                                      plane::common::SeekerType::TwoAxisGimbal,
                                      true,
                                      123456,
                                      {{"机械俯仰角（°）", -4.5},
                                       {"限位", false},
                                       {"状态", std::string("待机")},
                                       {"通道", std::int64_t{1}}}};
    TestCamera camera(mutex, changed, expected_pod_state);
    ZenohTransport observer;
    ZenohEndpoints endpoints;
    endpoints.config_file = zenoh_config;
    endpoints.listen = "tcp/127.0.0.1:" + std::to_string(available_port());
    require(observer.open(endpoints, error), error);
    require(observer.subscribe(
                "sendToStation",
                [&](const std::string& wire) {
                    plane::common::Message envelope;
                    std::string error;
                    plane::common::Ack ack;
                    PodState pod_state;
                    MidcourseState midcourse_state;
                    SelfCheckResult self_check_result;
                    if (!decode_envelope(wire, envelope, error) || envelope.senderId != config.plane_id) return;
                    std::lock_guard<std::mutex> lock(mutex);
                    if (envelope.type == MessageType::Ack && from_payload(envelope.payload, ack, error)) {
                        ack_ids.push_back(ack.ackId);
                    } else if (envelope.type == MessageType::PodState &&
                               from_payload(envelope.payload, pod_state, error)) {
                        pod_states.push_back(std::move(pod_state));
                        pod_report_times.push_back(std::chrono::steady_clock::now());
                    } else if (envelope.type == MessageType::MidcourseState &&
                               from_payload(envelope.payload, midcourse_state, error)) {
                        midcourse_states.push_back(std::move(midcourse_state));
                        midcourse_report_times.push_back(std::chrono::steady_clock::now());
                    } else if (envelope.type == MessageType::SelfCheckResult &&
                               from_payload(envelope.payload, self_check_result, error)) {
                        self_check_results.push_back(std::move(self_check_result));
                    } else {
                        return;
                    }
                    changed.notify_all();
                },
                error),
            error);
    require(observer.subscribe(
                "sendToAll",
                [&](const std::string& wire) {
                    Message envelope;
                    std::string error;
                    AgentInfo info;
                    if (!decode_envelope(wire, envelope, error) || envelope.type != MessageType::AgentInfo ||
                        envelope.senderId != config.plane_id || !from_payload(envelope.payload, info, error)) return;
                    std::lock_guard<std::mutex> lock(mutex);
                    pushes.push_back(info);
                    message_ids.push_back(envelope.messageId);
                    changed.notify_all();
                },
                error),
            error);
    auto wait_count = [&](std::size_t count) {
        std::unique_lock<std::mutex> lock(mutex);
        require(changed.wait_for(lock, std::chrono::seconds(4), [&]() { return pushes.size() >= count; }),
                "缺少 AgentInfo 上报");
        require(pushes.size() == count, "AgentInfo 重复上报");
        require(pushes.back().agentId == config.plane_id && pushes.back().agentType == AgentType::Vehicle &&
                    pushes.back().boardIp == config.board_ip && pushes.back().videoUrl == config.pod_video_url &&
                    pushes.back().isSim == config.is_sim && !message_ids.back().empty(),
                "上报的节点信息错误");
    };
    auto quiet = [&](std::size_t count) {
        std::unique_lock<std::mutex> lock(mutex);
        require(!changed.wait_for(lock, std::chrono::milliseconds(400), [&]() { return pushes.size() != count; }),
                "unexpected periodic or repeated push");
    };
    config.zenoh_connect = endpoints.listen;
    config.zenoh_listen = "tcp/127.0.0.1:" + std::to_string(available_port());
    plane::core::EventBus bus;
    bus.subscribe<AgentInfo>(events::kAgentInfoReceived, [&](const AgentInfo& info) {
        std::lock_guard<std::mutex> lock(mutex);
        received.push_back(info);
        changed.notify_all();
    });
    using ReceivedCommand = plane::communication::ReceivedControl<plane::common::Command>;
    using ReceivedTask = plane::communication::ReceivedControl<plane::common::TaskInfo>;
    bus.subscribe<ReceivedCommand>(events::kCommandReceived, [&](const ReceivedCommand& request) {
        const auto& command = request.value;
        std::lock_guard<std::mutex> lock(mutex);
        if (command.type == plane::common::CommandType::SelfCheck) {
            ++self_check_count;
            changed.notify_all();
            return;
        }
        expected_flight_command_received = command.commandId == "control-1" &&
                                           command.type == plane::common::CommandType::Hover;
        ++command_count;
        changed.notify_all();
    });
    bus.subscribe<ReceivedTask>(events::kTaskInfoReceived, [&](const ReceivedTask& request) {
        const auto& task = request.value;
        std::lock_guard<std::mutex> lock(mutex);
        latest_task_received = task;
        expected_task_received = task.taskId == "task-1" && task.taskAction == plane::common::TaskAction::Stop;
        ++task_count;
        changed.notify_all();
    });
    bus.subscribe<plane::state::GcsLinkState>(plane::state::events::kGcsLinkChanged,
                                              [&](const plane::state::GcsLinkState& link) {
                                                  std::lock_guard<std::mutex> lock(mutex);
                                                  gcs_links.push_back(link);
                                                  changed.notify_all();
                                              });
    auto wait_gcs_link = [&](std::size_t count, bool connected) {
        std::unique_lock<std::mutex> lock(mutex);
        require(changed.wait_for(lock, std::chrono::seconds(4), [&]() { return gcs_links.size() >= count; }),
                "缺少地面站链路状态变化");
        require(gcs_links.size() == count && gcs_links.back().connected == connected,
                "地面站链路状态或事件数量错误");
    };
    plane::state::StateStore store(bus, config);
    Tasks tasks;
    plane::communication::CommunicationModule module(bus, config, store, tasks, &camera);
    const auto previous_logger = spdlog::default_logger();
    auto capture_sink = std::make_shared<CaptureSink>();
    auto capture_logger = std::make_shared<spdlog::logger>("agent-info-test", capture_sink);
    capture_logger->set_level(spdlog::level::info);
    spdlog::set_default_logger(capture_logger);
    struct LoggerGuard {
        std::shared_ptr<spdlog::logger> previous;
        ~LoggerGuard() { spdlog::set_default_logger(std::move(previous)); }
    } logger_guard{previous_logger};

    const AgentInfo expected_agent_info{config.plane_id, AgentType::Vehicle, config.board_ip, config.pod_video_url,
                                        config.is_sim};
    std::string expected_agent_info_payload;
    require(to_payload(expected_agent_info, expected_agent_info_payload, error), error);
    const std::string expected_publish_log = "已发布 AgentInfo: payload=" + expected_agent_info_payload;
    const std::string expected_query_log = "已响应 AgentInfo 查询: payload=" + expected_agent_info_payload;

    require(module.init() && module.start(), "communication start failed");
    wait_count(1);  // 没有 GCS token 时，启动仍主动上报。
    quiet(1);
    require(capture_sink->count_exact(spdlog::level::info, expected_publish_log) == 1,
            "启动上报未打印完整 AgentInfo 载荷或重复打印");
    require(capture_sink->count_exact(spdlog::level::info, expected_query_log) == 0,
            "尚未查询时不应打印 AgentInfo 查询响应日志");

    auto encode_wire = [&](const Message& message) {
        std::string wire;
        std::string encode_error;
        require(encode_envelope(message, wire, encode_error), "编码信封失败: " + encode_error);
        return wire;
    };
    const std::string command_topic = "sendToPlane/" + config.plane_id;
    auto send_and_wait_for_ack = [&](const plane::common::Message& message) {
        std::size_t previous_count;
        {
            std::lock_guard<std::mutex> lock(mutex);
            previous_count = ack_ids.size();
        }
        require(observer.put(command_topic, encode_wire(message), error), error);
        std::unique_lock<std::mutex> lock(mutex);
        require(changed.wait_for(lock, std::chrono::seconds(4), [&]() {
                    return ack_ids.size() > previous_count && ack_ids.back() == message.messageId;
                }),
                "control Ack missing on sendToStation");
    };
    const Message flight_command{config.plane_id, "command-message", MessageType::Command,
                                 R"({"commandId":"control-1","type":"Hover"})"};
    const Message task_stop{"task-sender", "task-message", MessageType::TaskInfo,
                            R"({"taskId":"task-1","taskCode":"AntiUav","taskAction":"Stop"})"};
    send_and_wait_for_ack(flight_command);
    send_and_wait_for_ack(task_stop);
    send_and_wait_for_ack(flight_command);
    send_and_wait_for_ack(task_stop);
    {
        std::unique_lock<std::mutex> lock(mutex);
        require(changed.wait_for(lock, std::chrono::seconds(2), [&]() {
                    return expected_flight_command_received && expected_task_received && command_count >= 1 &&
                           task_count >= 1;
                }),
                "等待飞行指令或任务送达超时");
        require(command_count == 1 && task_count == 1, "飞行指令或任务未送达，或重传报文再次进入调度");
    }
    plane::common::TaskInfo seeded_task;
    seeded_task.taskId = "task-seeded";
    seeded_task.taskCode = plane::common::TaskCode::AntiUav;
    seeded_task.targetTrackId = "track-seed";
    seeded_task.taskAction = plane::common::TaskAction::Start;
    for (std::size_t i = 0; i < plane::common::kTaskTargetHistoryMaxFrames; ++i) {
        seeded_task.targetHistory.push_back(plane::common::GcsTarget{
            "track-seed",
            {32.1 + static_cast<double>(i) * 0.0001, 119.1, 20.0F, 90.0F},
            1'800'000'000'000LL + static_cast<std::int64_t>(i) * 500LL});
    }
    std::string seeded_task_payload;
    require(to_payload(seeded_task, seeded_task_payload, error), error);
    const Message task_start_seeded{"task-sender", "task-seeded-msg", MessageType::TaskInfo, seeded_task_payload};
    send_and_wait_for_ack(task_start_seeded);
    send_and_wait_for_ack(task_start_seeded);
    {
        std::unique_lock<std::mutex> lock(mutex);
        require(changed.wait_for(lock, std::chrono::seconds(2), [&]() { return task_count >= 2; }),
                "等待携带 targetHistory 的 TaskInfo 送达超时");
        require(task_count == 2 && latest_task_received.taskId == "task-seeded" &&
                    latest_task_received.targetHistory.size() == plane::common::kTaskTargetHistoryMaxFrames &&
                    latest_task_received.targetHistory.front().timestamp_ms == 1'800'000'000'000LL &&
                    latest_task_received.targetHistory.back().timestamp_ms == 1'800'000'009'500LL,
                "携带 targetHistory 的 TaskInfo 未正确送达或重传去重失效");
    }
    require(!store.gcs_link().connected, "没有 station liveliness 时业务报文错误更新地面站链路");

    const Message self_check{"check-station", "self-check", MessageType::Command,
                             R"({"commandId":"check-1","type":"SelfCheck"})"};
    require(observer.put("sendToAll", encode_wire(self_check), error), error);
    require(observer.put(command_topic,
                         encode_wire({"check-station", "bad-self-check", MessageType::Command,
                                      R"({"commandId":"","type":"SelfCheck"})"}), error),
            error);
    send_and_wait_for_ack(self_check);
    send_and_wait_for_ack(self_check);
    require(module.sendToStation(SelfCheckResult{"check-1", false, "飞控拒绝解锁"}), "自检失败结果发送失败");
    require(module.sendToStation(SelfCheckResult{"check-2", true, "解锁已确认"}), "自检成功结果发送失败");
    {
        std::unique_lock<std::mutex> lock(mutex);
        require(changed.wait_for(lock, std::chrono::seconds(4),
                                 [&]() { return self_check_results.size() >= 2 && self_check_count >= 1; }),
                "未收到自检结果或自检调度事件");
        require(self_check_count == 1, "自检重传或广播再次进入调度");
        require(self_check_results[0].commandId == "check-1" && !self_check_results[0].success &&
                    self_check_results[0].detail == "飞控拒绝解锁" &&
                    self_check_results[1].commandId == "check-2" && self_check_results[1].success &&
                    self_check_results[1].detail == "解锁已确认",
                "自检结果未保留 commandId、success 或 detail");
    }
    SelfCheckResult invalid_result;
    require(!from_payload(R"({"commandId":"check-1","success":"false","detail":"失败"})", invalid_result,
                          error),
            "接受字符串作为自检结果的 success");

    PodCommand decoded_pod_command;
    require(!from_payload(R"({"type":"SetRate","pitchRate_deg_s":true,"yawRate_deg_s":0})", decoded_pod_command,
                          error),
            "接受布尔值作为吊舱角速度");
    require(!from_payload(R"({"type":"SetAngles","pitch_deg":3})", decoded_pod_command, error),
            "接受缺少偏航角的吊舱指令");
    require(!from_payload(R"({"type":"SetRate","pitchRate_deg_s":1e999,"yawRate_deg_s":0})", decoded_pod_command,
                          error),
            "接受超出表示范围的吊舱角速度");
    require(!from_payload(R"({"type":"LockClickTarget","targetX":0.5})", decoded_pod_command, error),
            "接受缺少 targetY 的点选锁定指令");
    require(!from_payload(R"({"type":"LockClickTarget","targetX":true,"targetY":0.5})", decoded_pod_command,
                          error),
            "接受布尔值作为 targetX");
    require(!from_payload(R"({"type":"LockClickTarget","targetX":"0.5","targetY":0.5})", decoded_pod_command,
                          error),
            "接受字符串作为 targetX");
    require(!from_payload(R"({"type":"LockClickTarget","targetX":null,"targetY":0.5})", decoded_pod_command,
                          error),
            "接受 null 作为 targetX");
    require(!from_payload(R"({"type":"LockClickTarget","targetX":-0.001,"targetY":0.5})", decoded_pod_command,
                          error),
            "接受小于零的 targetX");
    require(!from_payload(R"({"type":"LockClickTarget","targetX":0.5,"targetY":1.001})", decoded_pod_command,
                          error),
            "接受大于一的 targetY");

    const std::vector<PodCommand> new_pod_commands{
        [] {
            PodCommand command;
            command.type = PodCommandType::LockClickTarget;
            command.targetX = 0.25;
            command.targetY = 0.75;
            return command;
        }(),
        PodCommand{PodCommandType::AutoLockTarget},
        PodCommand{PodCommandType::UnlockTarget},
        PodCommand{PodCommandType::EnableDetection},
        PodCommand{PodCommandType::DisableDetection},
        PodCommand{PodCommandType::EnableElectricLock},
        PodCommand{PodCommandType::DisableElectricLock},
    };
    for (const auto& command : new_pod_commands) {
        std::string payload;
        PodCommand round_trip;
        require(to_payload(command, payload, error) && from_payload(payload, round_trip, error),
                "新增吊舱指令 JSON 往返失败");
        require(round_trip.type == command.type && round_trip.targetX == command.targetX &&
                    round_trip.targetY == command.targetY,
                "新增吊舱指令 JSON 往返结果错误");
    }
    PodCommand invalid_target;
    invalid_target.type = PodCommandType::LockClickTarget;
    invalid_target.targetX = std::numeric_limits<double>::infinity();
    invalid_target.targetY = 0.5;
    std::string invalid_target_payload;
    require(!to_payload(invalid_target, invalid_target_payload, error), "序列化接受非有限 targetX");
    invalid_target.targetX = 0.5;
    invalid_target.targetY = -0.01;
    require(!to_payload(invalid_target, invalid_target_payload, error), "序列化接受越界 targetY");

    const Message zero_pitch{"pod-station", "zero-pitch", MessageType::PodCommand, R"({"type":"ZeroPitch"})"};
    const Message zero_yaw{"pod-station", "zero-yaw", MessageType::PodCommand, R"({"type":"ZeroYaw"})"};
    require(observer.put("sendToAll", encode_wire(zero_pitch), error), error);
    require(observer.put("sendToPlane/other-plane", encode_wire(zero_yaw), error), error);
    require(observer.put(command_topic,
                         encode_wire({"pod-station", "bad-angle", MessageType::PodCommand,
                                      R"({"type":"SetAngles","pitch_deg":3})"}), error),
            error);
    require(observer.put(command_topic,
                         encode_wire({"pod-station", "bad-target", MessageType::PodCommand,
                                      R"({"type":"LockClickTarget","targetX":0.5,"targetY":false})"}),
                         error),
            error);
    send_and_wait_for_ack(zero_pitch);
    send_and_wait_for_ack(zero_pitch);
    send_and_wait_for_ack({"another-pod-station", zero_pitch.messageId, MessageType::PodCommand, zero_pitch.payload});
    send_and_wait_for_ack(zero_yaw);

    const std::vector<Message> new_pod_messages{
        {"pod-station", "lock-click-target", MessageType::PodCommand,
         R"({"type":"LockClickTarget","targetX":0.25,"targetY":0.75})"},
        {"pod-station", "auto-lock-target", MessageType::PodCommand, R"({"type":"AutoLockTarget"})"},
        {"pod-station", "unlock-target", MessageType::PodCommand, R"({"type":"UnlockTarget"})"},
        {"pod-station", "enable-detection", MessageType::PodCommand, R"({"type":"EnableDetection"})"},
        {"pod-station", "disable-detection", MessageType::PodCommand, R"({"type":"DisableDetection"})"},
        {"pod-station", "enable-electric-lock", MessageType::PodCommand, R"({"type":"EnableElectricLock"})"},
        {"pod-station", "disable-electric-lock", MessageType::PodCommand, R"({"type":"DisableElectricLock"})"},
    };
    for (const auto& message : new_pod_messages) {
        send_and_wait_for_ack(message);
        send_and_wait_for_ack(message);
    }

    auto publish_rate = [&](const std::string& id, double pitch, double yaw) {
        Message message{"pod-station", id, MessageType::PodCommand, {}};
        require(to_payload(PodCommand{PodCommandType::SetRate, pitch, yaw}, message.payload, error), error);
        require(observer.put(command_topic, encode_wire(message), error), error);
    };
    const auto before_rate = std::chrono::steady_clock::now();
    publish_rate("rate", 2.5, -3.5);
    publish_rate("stop", 0.0, 0.0);
    send_and_wait_for_ack({"pod-station", "angles", MessageType::PodCommand,
                           R"({"type":"SetAngles","pitch_deg":-12.0,"yaw_deg":20.0})"});
    {
        std::unique_lock<std::mutex> lock(mutex);
        require(changed.wait_for(lock, std::chrono::seconds(4), [&]() { return pod_states.size() >= 3; }),
                "缺少周期吊舱状态");
        require(camera.commands.size() == 13 && camera.commands[0].type == PodCommandType::ZeroPitch &&
                    camera.commands[1].type == PodCommandType::ZeroPitch &&
                    camera.commands[2].type == PodCommandType::ZeroYaw &&
                    camera.commands[3].type == PodCommandType::LockClickTarget &&
                    camera.commands[3].targetX == 0.25 && camera.commands[3].targetY == 0.75 &&
                    camera.commands[4].type == PodCommandType::AutoLockTarget &&
                    camera.commands[5].type == PodCommandType::UnlockTarget &&
                    camera.commands[6].type == PodCommandType::EnableDetection &&
                    camera.commands[7].type == PodCommandType::DisableDetection &&
                    camera.commands[8].type == PodCommandType::EnableElectricLock &&
                    camera.commands[9].type == PodCommandType::DisableElectricLock &&
                    camera.commands[10].type == PodCommandType::SetRate &&
                    camera.commands[10].pitchRate_deg_s == 2.5 && camera.commands[10].yawRate_deg_s == -3.5 &&
                    camera.commands[11].type == PodCommandType::SetRate &&
                    camera.commands[11].pitchRate_deg_s == 0.0 && camera.commands[11].yawRate_deg_s == 0.0 &&
                    camera.commands[12].type == PodCommandType::SetAngles && camera.commands[12].pitch_deg == -12.0 &&
                    camera.commands[12].yaw_deg == 20.0 && camera.received_times[10] >= before_rate &&
                    camera.received_times[11] >= camera.received_times[10],
                "吊舱指令单播、解码、去重或顺序有误");
        require(ack_ids == std::vector<std::string>{"command-message", "task-message", "command-message",
                                                    "task-message", "task-seeded-msg", "task-seeded-msg", "self-check",
                                                    "self-check", "zero-pitch", "zero-pitch", "zero-pitch", "zero-yaw",
                                                    "lock-click-target", "lock-click-target", "auto-lock-target",
                                                    "auto-lock-target", "unlock-target", "unlock-target",
                                                    "enable-detection", "enable-detection", "disable-detection",
                                                    "disable-detection", "enable-electric-lock", "enable-electric-lock",
                                                    "disable-electric-lock", "disable-electric-lock", "angles"},
                "飞行控制或吊舱指令回执有误");
        require(command_count == 1 && task_count == 2, "吊舱操作误入飞行指令或任务流程");
        require(pod_states.back().planeId == expected_pod_state.planeId &&
                    pod_states.back().model == expected_pod_state.model &&
                    pod_states.back().seekerType == expected_pod_state.seekerType && pod_states.back().connected &&
                    pod_states.back().timestamp_ms == expected_pod_state.timestamp_ms &&
                    pod_states.back().fields == expected_pod_state.fields,
                "吊舱状态及中文键或 JSON 标量类型有误");
        const auto report_span = pod_report_times[2] - pod_report_times[0];
        require(report_span >= std::chrono::milliseconds(420) && report_span <= std::chrono::milliseconds(700),
                "吊舱状态上报与 4 Hz 配置不符");
    }

    Message reply;
    require(queryAgent(observer, config.plane_id, reply, error), error);
    AgentInfo info;
    require(from_payload(reply.payload, info, error) && info.agentType == AgentType::Vehicle &&
                info.boardIp == config.board_ip && info.videoUrl == config.pod_video_url && info.isSim,
            "查询结果与本机配置不一致");
    require(capture_sink->count_exact(spdlog::level::info, expected_query_log) == 1,
            "响应查询未打印完整 AgentInfo 载荷");
    require(!queryAgent(observer, "*", reply, error) && !error.empty(), "接受通配 agentId");
    require(!queryAgent(observer, "invalid/id", reply, error) && !error.empty(), "接受多段 agentId");
    require(!queryAgent(observer, config.plane_id, reply, error, 0), "接受无效超时");
    require(!queryAgent(observer, "missing-agent", reply, error, 100) && !error.empty(), "不存在的节点查询成功");
    std::string raw;
    require(!observer.query("queryToAgent/" + config.plane_id + "/Unknown", raw, error, 500),
            "接受无效查询地址");
    require(!observer.query("queryToAgent/*/AgentInfo", raw, error, 500), "接受通配查询地址");
    require(!from_payload(R"({"agentId":"bad","agentType":"Unknown","boardIp":"","videoUrl":"","isSim":true})",
                          info, error), "接受未知 AgentType");
    require(!from_payload(R"({"agentId":"bad","agentType":"Vehicle","boardIp":"","videoUrl":"","isSim":"true"})",
                          info, error), "接受字符串 isSim");
    require(!from_payload(R"({"agentId":"bad","agentType":"Vehicle","boardIp":"","videoUrl":""})", info, error),
            "接受缺字段 AgentInfo");

    ZenohTransport station_a;
    ZenohTransport station_b;
    ZenohEndpoints station_endpoints;
    station_endpoints.config_file = zenoh_config;
    station_endpoints.connect = config.zenoh_listen;
    const AgentInfo a_info{"test-station-a", AgentType::GroundStation, "192.168.1.2", "", false};
    const AgentInfo b_info{"test-station-b", AgentType::GroundStation, "", "", false};
    auto agent_message = [&](const AgentInfo& value, const std::string& message_id) {
        Message message{value.agentId, message_id, MessageType::AgentInfo, {}};
        require(to_payload(value, message.payload, error), error);
        return message;
    };
    auto declare_reply = [&](ZenohTransport& transport, const std::string& agent_id, const Message& message) {
        require(transport.declare_queryable(
                    agent_query_key(agent_id),
                    [message](const std::string&, std::string& wire, std::string& query_error) {
                        return encode_envelope(message, wire, query_error);
                    },
                    error),
                error);
    };
    auto start_station = [&](ZenohTransport& station, const AgentInfo& value, std::size_t expected_pushes) {
        require(station.open(station_endpoints, error), error);
        const Message message = agent_message(value, value.agentId + "-info");
        require(station.subscribe(
                    "sendToAll",
                    [&, station_id = value.agentId](const std::string& wire) {
                        Message envelope;
                        std::string decode_error;
                        if (!decode_envelope(wire, envelope, decode_error) || envelope.type != MessageType::AgentInfo ||
                            envelope.senderId != config.plane_id) return;
                        std::lock_guard<std::mutex> lock(mutex);
                        ++station_pushes[station_id];
                        changed.notify_all();
                    },
                    error),
                error);
        declare_reply(station, value.agentId, message);
        std::size_t previous_pushes;
        {
            std::lock_guard<std::mutex> lock(mutex);
            previous_pushes = station_pushes[value.agentId];
        }
        require(station.declare_liveliness_token(station_liveliness_key(value.agentId), error), error);
        wait_count(expected_pushes);
        {
            std::unique_lock<std::mutex> lock(mutex);
            require(changed.wait_for(lock, std::chrono::seconds(4), [&]() {
                        return station_pushes[value.agentId] > previous_pushes;
                    }),
                    "地面站未收到机载 AgentInfo");
        }
        require(station.put("sendToAll", encode_wire(message), error), error);
    };
    auto wait_received = [&](std::size_t count, const AgentInfo& expected) {
        std::unique_lock<std::mutex> lock(mutex);
        require(changed.wait_for(lock, std::chrono::seconds(4), [&]() { return received.size() >= count; }),
                "机载未收到 AgentInfo");
        require(received.size() == count && received.back().agentId == expected.agentId &&
                    received.back().agentType == expected.agentType && received.back().boardIp == expected.boardIp &&
                    received.back().videoUrl == expected.videoUrl && received.back().isSim == expected.isSim,
                "机载接收的节点信息错误");
    };
    start_station(station_a, a_info, 2);
    wait_gcs_link(1, true);
    wait_received(1, a_info);
    require(station_a.declare_liveliness_token(station_liveliness_key(a_info.agentId), error), error);
    wait_count(2);
    quiet(2);
    wait_gcs_link(1, true);
    start_station(station_b, b_info, 3);
    wait_gcs_link(1, true);
    wait_received(2, b_info);
    require(module.queryAgent(a_info.agentId, reply, error), error);
    require(from_payload(reply.payload, info, error) && info.agentType == AgentType::GroundStation &&
                info.boardIp == a_info.boardIp && !info.isSim,
            "机载查询地面站信息失败");
    Message invalid = agent_message(b_info, "wrong-sender");
    invalid.senderId = "unknown-station";
    require(station_b.put("sendToAll", encode_wire(invalid), error), error);
    quiet(3);
    {
        std::lock_guard<std::mutex> lock(mutex);
        require(received.size() == 2, "接受 agentId 与 senderId 不一致的广播");
    }
    require(observer.declare_liveliness_token(plane_liveliness_key("peer-aircraft"), error), error);
    wait_count(4);
    quiet(4);
    station_a.close();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    wait_gcs_link(1, true);
    start_station(station_a, a_info, 5);
    wait_gcs_link(1, true);
    wait_received(3, a_info);
    quiet(5);
    station_b.close();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    wait_gcs_link(1, true);
    station_a.close();
    wait_gcs_link(2, false);
    start_station(station_a, a_info, 6);
    wait_gcs_link(3, true);
    wait_received(4, a_info);
    quiet(6);
    {
        std::lock_guard<std::mutex> lock(mutex);
        for (std::size_t index = 1; index < message_ids.size(); ++index) {
            require(message_ids[index - 1] != message_ids[index], "报文 ID 重复");
        }
    }
    // GCS 先在线再启动飞机：history 发现与启动待发送合并。
    module.stop();
    wait_gcs_link(4, false);
    config.pod_state_report_hz = 5;
    {
        std::lock_guard<std::mutex> lock(mutex);
        pod_report_times.clear();
    }
    require(module.start(), "机载重启失败");
    wait_count(7);
    wait_gcs_link(5, true);
    {
        std::unique_lock<std::mutex> lock(mutex);
        require(changed.wait_for(lock, std::chrono::seconds(4), [&]() { return pod_report_times.size() >= 3; }),
                "缺少默认频率的吊舱状态");
        const auto report_span = pod_report_times[2] - pod_report_times[0];
        require(report_span >= std::chrono::milliseconds(330) && report_span <= std::chrono::milliseconds(480),
                "吊舱状态上报与默认 5 Hz 不符");
    }
    module.stop();
    wait_gcs_link(6, false);
    const auto publish_log_count = capture_sink->count_exact(spdlog::level::info, expected_publish_log);
    std::size_t total_pushes = 0;
    {
        std::lock_guard<std::mutex> lock(mutex);
        total_pushes = pushes.size();
    }
    require(total_pushes >= 7 && total_pushes <= 8 && publish_log_count == total_pushes,
            "AgentInfo 完整上报日志次数与实际事件广播次数不一致: log_count=" + std::to_string(publish_log_count) +
                " pushes=" + std::to_string(total_pushes));
    require(capture_sink->count_exact(spdlog::level::info, expected_query_log) == 1,
            "AgentInfo 查询响应日志次数异常");

    // 验证 MidcourseState 序列化往返、非有限数清洗、非法输入拒绝，以及无吊舱时按 pod_state_report_hz 上报与退出停发。
    {
        MidcourseState sample;
        sample.taskId = "task-midcourse-1";
        sample.seq = 12;
        sample.ned_origin = {39.9, 116.3, 50.0F, 0.0F};
        sample.target_age_s = 0.2;
        sample.phase = "TrajectoryTracking";
        sample.handover_feasible = true;
        sample.handover_geo = {39.905, 116.302, 130.0F, 80.0F};
        sample.handover_vel_ned_m_s = {12.5, -3.2, -1.0};
        sample.handover_t_h_s = 18.4;
        sample.eta_s = 12.1;
        sample.handover_ready = false;
        sample.trajectory_kind = "Handover";
        sample.trajectory_id = 3;
        sample.trajectory_t_s = 6.3;
        sample.trajectory_duration_s = 18.4;
        sample.trajectory_point_count = 2;
        sample.trajectory_points = {
            TrajectoryPoint{0.0F, {0.0F, 0.0F, -30.0F}},
            TrajectoryPoint{0.5F, {10.2F, -3.4F, -25.0F}},
        };
        std::string encoded;
        require(to_payload(sample, encoded, error), "MidcourseState 编码失败: " + error);
        MidcourseState decoded;
        require(from_payload(encoded, decoded, error), "MidcourseState 解码失败: " + error);
        require(decoded.taskId == "task-midcourse-1" && decoded.seq == 12 && decoded.phase == "TrajectoryTracking" &&
                    decoded.handover_feasible && !decoded.handover_ready && decoded.trajectory_kind == "Handover" &&
                    decoded.trajectory_id == 3 && decoded.trajectory_point_count == 2 &&
                    decoded.trajectory_points.size() == 2 && decoded.trajectory_points[1].t_s == 0.5F &&
                    decoded.trajectory_points[1].pos_ned_m[0] == 10.2F &&
                    decoded.trajectory_points[1].pos_ned_m[1] == -3.4F &&
                    decoded.trajectory_points[1].pos_ned_m[2] == -25.0F,
                "MidcourseState 往返数据不一致");

        MidcourseState mismatch = sample;
        mismatch.trajectory_point_count = 3;
        require(!to_payload(mismatch, encoded, error), "trajectory_point_count 与轨迹点数不一致时应拒绝编码");

        MidcourseState invalid_midcourse;
        require(!from_payload(R"({"taskId":"task-midcourse-1","seq":1,"ned_origin":{},"target_age_s":0,"phase":"Unknown","handover_feasible":false,"handover_geo":{},"handover_vel_ned_m_s":[1,2],"handover_t_h_s":0,"eta_s":-1,"handover_ready":false,"trajectory_kind":"None","trajectory_id":0,"trajectory_t_s":0,"trajectory_duration_s":0,"trajectory_point_count":0,"trajectory_points":[]})",
                              invalid_midcourse, error),
                "接受非法长度的 handover_vel_ned_m_s");
        require(!from_payload(R"({"seq":1,"ned_origin":{},"target_age_s":0,"phase":"Unknown","handover_feasible":false,"handover_geo":{},"handover_vel_ned_m_s":[0,0,0],"handover_t_h_s":0,"eta_s":-1,"handover_ready":false,"trajectory_kind":"None","trajectory_id":0,"trajectory_t_s":0,"trajectory_duration_s":0,"trajectory_point_count":0,"trajectory_points":[]})",
                              invalid_midcourse, error),
                "接受缺少 taskId 的 MidcourseState");
        require(!from_payload(R"({"taskId":123,"seq":1,"ned_origin":{},"target_age_s":0,"phase":"Unknown","handover_feasible":false,"handover_geo":{},"handover_vel_ned_m_s":[0,0,0],"handover_t_h_s":0,"eta_s":-1,"handover_ready":false,"trajectory_kind":"None","trajectory_id":0,"trajectory_t_s":0,"trajectory_duration_s":0,"trajectory_point_count":0,"trajectory_points":[]})",
                              invalid_midcourse, error),
                "接受非字符串 taskId 的 MidcourseState");

        TestMidcourseProvider midcourse_provider;
        plane::communication::CommunicationModule midcourse_only_module(bus, config, store, tasks, nullptr,
                                                                        &midcourse_provider);
        {
            std::lock_guard<std::mutex> lock(mutex);
            midcourse_states.clear();
            midcourse_report_times.clear();
        }
        require(midcourse_only_module.init() && midcourse_only_module.start(), "无吊舱通信模块启动失败");
        std::this_thread::sleep_for(std::chrono::milliseconds(350));
        {
            std::lock_guard<std::mutex> lock(mutex);
            require(midcourse_states.empty(), "未进入中制导时不应上报 MidcourseState");
        }
        midcourse_provider.set(sample);
        {
            std::unique_lock<std::mutex> lock(mutex);
            require(changed.wait_for(lock, std::chrono::seconds(4), [&]() { return midcourse_report_times.size() >= 3; }),
                    "无吊舱配置下未收到 MidcourseState 上报");
            const auto span = midcourse_report_times[2] - midcourse_report_times[0];
            require(span >= std::chrono::milliseconds(330) && span <= std::chrono::milliseconds(480),
                    "MidcourseState 上报频率与 pod_state_report_hz(5 Hz) 不符");
            require(midcourse_states.back().taskId == "task-midcourse-1" && midcourse_states.back().seq == 12 &&
                        midcourse_states.back().phase == "TrajectoryTracking" &&
                        midcourse_states.back().trajectory_points.size() == 2,
                    "收到的 MidcourseState 载荷内容不符");
        }
        midcourse_provider.set(std::nullopt);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        std::size_t count_after_clear = 0;
        {
            std::lock_guard<std::mutex> lock(mutex);
            count_after_clear = midcourse_states.size();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(450));
        {
            std::lock_guard<std::mutex> lock(mutex);
            require(midcourse_states.size() == count_after_clear, "退出中制导清空快照后仍继续上报 MidcourseState");
        }
        midcourse_only_module.stop();
    }

    station_a.close();
    station_b.close();
    require(!queryAgent(observer, config.plane_id, reply, error, 100), "停机后查询接口仍然有效");
    declare_reply(observer, "wrong-sender", agent_message(a_info, "invalid-reply-sender"));
    require(!queryAgent(observer, "wrong-sender", reply, error), "接受发送方不匹配的查询响应");
    Message wrong_payload = agent_message(a_info, "invalid-reply-payload");
    wrong_payload.senderId = "wrong-payload";
    declare_reply(observer, "wrong-payload", wrong_payload);
    require(!queryAgent(observer, "wrong-payload", reply, error), "接受 agentId 不匹配的查询响应");
    declare_reply(observer, "wrong-type", {"wrong-type", "invalid-reply-type", MessageType::VehicleState, "{}"});
    require(!queryAgent(observer, "wrong-type", reply, error), "接受类型不匹配的查询响应");
    observer.close();
    return 0;
}

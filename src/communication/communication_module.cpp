#include "communication/communication_module.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>
#include <vector>

#include "camera/camera_control_api.h"
#include "communication/communication_events.h"
#include "communication/plane_query.h"
#include "communication/serialization.h"
#include "core/time_utils.h"
#include "flight_control/flight_control_events.h"

namespace plane::communication {

using plane::core::now_ms;

namespace {

constexpr int kWorkerTickMs = 50;
constexpr std::size_t kRecentPodCommandLimit = 1024;
constexpr std::size_t kRecentFlightControlLimit = 1024;
constexpr std::size_t kAlertQueueLimit = 256;

bool is_reliable(plane::common::MessageType type) {
    return type == plane::common::MessageType::Alert || type == plane::common::MessageType::Ack;
}

template <typename T>
struct MessageTypeOf;

template <>
struct MessageTypeOf<plane::common::Alert> {
    static constexpr auto value = plane::common::MessageType::Alert;
};

template <>
struct MessageTypeOf<plane::common::Ack> {
    static constexpr auto value = plane::common::MessageType::Ack;
};

template <>
struct MessageTypeOf<plane::common::AgentInfo> {
    static constexpr auto value = plane::common::MessageType::AgentInfo;
};

template <>
struct MessageTypeOf<plane::common::VehicleState> {
    static constexpr auto value = plane::common::MessageType::VehicleState;
};

template <>
struct MessageTypeOf<plane::common::TaskState> {
    static constexpr auto value = plane::common::MessageType::TaskState;
};

template <>
struct MessageTypeOf<plane::common::PodState> {
    static constexpr auto value = plane::common::MessageType::PodState;
};

template <>
struct MessageTypeOf<plane::common::SelfCheckResult> {
    static constexpr auto value = plane::common::MessageType::SelfCheckResult;
};

template <>
struct MessageTypeOf<plane::common::MidcourseState> {
    static constexpr auto value = plane::common::MessageType::MidcourseState;
};

bool make_message(const std::string& sender_id, const OutgoingMessage& value, plane::common::Message& out,
                  std::string& error) {
    static std::atomic<std::uint64_t> counter{0};
    static const std::string session_id = std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
    return std::visit(
        [&](const auto& payload_value) -> bool {
            std::string payload;
            if (!to_payload(payload_value, payload, error)) {
                return false;
            }
            using Payload = std::decay_t<decltype(payload_value)>;
            out = {sender_id, sender_id + "-" + session_id + "-" + std::to_string(++counter),
                   MessageTypeOf<Payload>::value,
                   std::move(payload)};
            return true;
        },
        value);
}

}  // namespace

CommunicationModule::CommunicationModule(plane::core::EventBus& event_bus, const plane::core::AppConfig& config,
                                         plane::state::StateStoreApi& state_store,
                                         plane::task::TaskStateProvider& task_state_provider,
                                         plane::camera::CameraControlApi* camera,
                                         plane::task::MidcourseStateProvider* midcourse_state_provider)
    : event_bus_(event_bus), config_(config), state_store_(state_store), task_state_provider_(task_state_provider),
      camera_(camera), midcourse_state_provider_(midcourse_state_provider) {}

CommunicationModule::~CommunicationModule() { stop(); }

std::string CommunicationModule::name() const { return "通信"; }

bool CommunicationModule::init() {
    {
        std::lock_guard<std::mutex> lock(rx_mutex_);
        accepting_alerts_ = true;
    }
    if (!diagnostic_subscribed_) {
        event_bus_.subscribe<plane::common::Alert>(
            plane::flight_control::events::kDiagnostic,
            [this](const plane::common::Alert& alert) { enqueue_alert(alert); });
        diagnostic_subscribed_ = true;
    }
    SPDLOG_INFO("模块初始化完成: {}", name());
    return true;
}

bool CommunicationModule::start() {
    const std::string query_key = agent_query_key(config_.plane_id);
    if (query_key.empty()) {
        report_error("plane_id 不能用作查询 agentId");
        return false;
    }
    ZenohEndpoints endpoints;
    endpoints.config_file = config_.zenoh_config_file;
    endpoints.connect = config_.zenoh_connect;
    endpoints.listen = config_.zenoh_listen;
    endpoints.debug_log = config_.debug_zenoh_log;

    std::string error;
    if (!transport_.open(endpoints, error)) {
        report_error("Zenoh 打开失败: " + error);
        return false;
    }
    if (!transport_.subscribe("sendToPlane/" + config_.plane_id,
                              [this](const std::string& payload) { enqueue_wire(payload, true); }, error)) {
        report_error("订阅 sendToPlane 失败: " + error);
        return false;
    }
    if (!transport_.subscribe(std::string(plane::common::topic_sendToAll),
                              [this](const std::string& payload) { enqueue_wire(payload, false); }, error)) {
        report_error("订阅 sendToAll 失败: " + error);
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(presence_mutex_);
        presence_active_ = true;
        online_planes_.clear();
        online_stations_.clear();
        agent_info_pending_ = true;
    }
    if (!transport_.subscribe_liveliness(
            plane_liveliness_key("*"),
            [this](const std::string& key_expr, bool online) { on_peer_liveliness(key_expr, online); },
            error) ||
        !transport_.subscribe_liveliness(
            station_liveliness_key("*"),
            [this](const std::string& key_expr, bool online) { on_station_liveliness(key_expr, online); },
            error) ||
        !transport_.declare_queryable(
            query_key,
            [this, query_key](const std::string& key, std::string& reply, std::string& error) {
                if (key != query_key) {
                    error = "AgentInfo 查询必须指定精确的 agentId";
                    return false;
                }
                plane::common::Message message;
                if (!make_message(config_.plane_id, agent_info(), message, error)) return false;
                reply = encode_envelope(message);
                return true;
            },
            error) ||
        !transport_.declare_liveliness_token(plane_liveliness_key(config_.plane_id), error)) {
        report_error("节点存活性或 AgentInfo 查询接口声明失败: " + error);
        return false;
    }

    running_ = true;
    worker_ = std::thread([this]() { worker_loop(); });
    SPDLOG_INFO("通信模块已启动: plane_id={}", config_.plane_id);
    SPDLOG_INFO("模块启动完成: {}", name());
    return true;
}

void CommunicationModule::stop() {
    {
        std::lock_guard<std::mutex> lock(rx_mutex_);
        accepting_alerts_ = false;
        alert_queue_.clear();
        running_ = false;
    }
    rx_cv_.notify_all();
    {
        std::lock_guard<std::mutex> lock(presence_mutex_);
        presence_active_ = false;
        online_planes_.clear();
        online_stations_.clear();
        agent_info_pending_ = false;
        state_store_.set_gcs_link_connected(false);
    }
    if (worker_.joinable()) {
        worker_.join();
    }
    transport_.close();
    {
        std::lock_guard<std::mutex> lock(rx_mutex_);
        rx_queue_.clear();
    }
    recent_pod_commands_.clear();
    recent_flight_controls_.clear();
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_.clear();
}

void CommunicationModule::release() {}

bool CommunicationModule::sendToStation(const OutgoingMessage& message) {
    if (const auto* alert = std::get_if<plane::common::Alert>(&message)) {
        return enqueue_alert(*alert);
    }
    return send_message(std::string(plane::common::topic_sendToStation), message);
}

bool CommunicationModule::sendToPlane(const std::string& plane_id, const OutgoingMessage& message) {
    return send_message("sendToPlane/" + plane_id, message);
}

bool CommunicationModule::sendToAll(const OutgoingMessage& message) {
    return send_message(std::string(plane::common::topic_sendToAll), message);
}

bool CommunicationModule::queryAgent(const std::string& agent_id, plane::common::Message& reply,
                                     std::string& error, int timeout_ms) {
    return plane::communication::queryAgent(transport_, agent_id, reply, error, timeout_ms);
}

plane::common::AgentInfo CommunicationModule::agent_info() const {
    return {config_.plane_id, plane::common::AgentType::Vehicle, config_.board_ip, config_.pod_video_url, config_.is_sim};
}

void CommunicationModule::enqueue_wire(std::string raw, bool unicast) {
    const auto received_at = std::chrono::steady_clock::now();
    {
        std::lock_guard<std::mutex> lock(rx_mutex_);
        const auto limit = static_cast<std::size_t>(config_.comm_rx_queue_max);
        if (rx_queue_.size() >= limit) {
            rx_queue_.pop_front();
            SPDLOG_WARN("通信接收队列已满，丢弃最旧消息");
        }
        rx_queue_.push_back({std::move(raw), unicast, received_at});
    }
    rx_cv_.notify_one();
}

bool CommunicationModule::enqueue_alert(const plane::common::Alert& alert) {
    bool dropped = false;
    {
        std::lock_guard<std::mutex> lock(rx_mutex_);
        if (!accepting_alerts_) {
            return false;
        }
        if (alert_queue_.size() >= kAlertQueueLimit) {
            alert_queue_.pop_front();
            dropped = true;
        }
        alert_queue_.push_back(alert);
    }
    rx_cv_.notify_one();
    if (dropped) {
        SPDLOG_WARN("告警发送队列已满，丢弃最旧告警");
    }
    return true;
}

void CommunicationModule::on_peer_liveliness(const std::string& key_expr, bool online) {
    static const std::string prefix = plane_liveliness_key("");
    if (key_expr.compare(0, prefix.size(), prefix) != 0) {
        return;
    }
    const std::string plane_id = key_expr.substr(prefix.size());
    if (!is_valid_agent_id(plane_id) || plane_id == config_.plane_id) {
        return;
    }
    bool changed = false;
    {
        std::lock_guard<std::mutex> lock(presence_mutex_);
        if (!presence_active_) return;
        changed = online ? online_planes_.insert(plane_id).second : online_planes_.erase(plane_id) != 0;
        if (changed && online) {
            agent_info_pending_ = true;
        }
    }
    if (!changed) return;
    if (online) {
        SPDLOG_INFO("他机上线: {}", plane_id);
    } else {
        SPDLOG_INFO("他机下线: {}", plane_id);
    }
}

void CommunicationModule::on_station_liveliness(const std::string& key_expr, bool online) {
    static const std::string prefix = station_liveliness_key("");
    if (key_expr.compare(0, prefix.size(), prefix) != 0) {
        return;
    }
    const std::string station_id = key_expr.substr(prefix.size());
    if (!is_valid_agent_id(station_id)) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(presence_mutex_);
        if (!presence_active_) return;
        const bool changed =
            online ? online_stations_.insert(station_id).second : online_stations_.erase(station_id) != 0;
        if (changed && online) {
            agent_info_pending_ = true;
        }
        if (changed) {
            state_store_.set_gcs_link_connected(!online_stations_.empty());
        }
    }
}

void CommunicationModule::worker_loop() {
    using Clock = std::chrono::steady_clock;
    const auto worker_period = std::chrono::milliseconds(kWorkerTickMs);
    const auto pod_period = std::chrono::microseconds(1000000 / std::clamp(config_.pod_state_report_hz, 1, 1000000));
    const bool has_periodic_station_report = camera_ != nullptr || midcourse_state_provider_ != nullptr;
    auto next_pod_report = Clock::now();
    while (running_) {
        std::deque<IncomingMessage> batch;
        std::deque<plane::common::Alert> alerts;
        {
            std::unique_lock<std::mutex> lock(rx_mutex_);
            const auto worker_deadline = Clock::now() + worker_period;
            const auto deadline =
                has_periodic_station_report ? std::min(worker_deadline, next_pod_report) : worker_deadline;
            rx_cv_.wait_until(lock, deadline,
                              [this]() {
                                  return !rx_queue_.empty() || !alert_queue_.empty() || agent_info_pending_ || !running_;
                              });
            if (!running_) {
                break;
            }
            batch.swap(rx_queue_);
            alerts.swap(alert_queue_);
        }
        for (const auto& alert : alerts) {
            if (!running_) {
                break;
            }
            // 直接使用发送入口，避免 Alert 经 sendToStation 再次进入队列。
            if (!send_message(std::string(plane::common::topic_sendToStation), alert)) {
                SPDLOG_ERROR("告警发送失败: type={} detail={}", alert.type, alert.detail);
            }
        }
        for (const auto& incoming : batch) {
            if (!running_) {
                break;
            }
            on_wire_message(incoming);
        }
        if (!running_) {
            break;
        }
        if (agent_info_pending_.exchange(false)) {
            if (sendToAll(agent_info())) {
                SPDLOG_INFO("已发布 AgentInfo: agentId={}", config_.plane_id);
            }
        }
        report_states();
        const auto now = Clock::now();
        if (has_periodic_station_report && now >= next_pod_report) {
            next_pod_report = now + pod_period;
            if (camera_) {
                if (auto state = camera_->pod_state()) {
                    sendToStation(*state);
                }
            }
            if (midcourse_state_provider_) {
                if (auto state = midcourse_state_provider_->midcourse_state()) {
                    sendToStation(*state);
                }
            }
        }
        check_pending();
    }
}

void CommunicationModule::on_wire_message(const IncomingMessage& incoming) {
    plane::common::Message envelope;
    std::string error;
    if (!decode_envelope(incoming.wire, envelope, error)) {
        report_error("报文解析失败: " + error);
        return;
    }
    if (envelope.senderId == config_.plane_id && envelope.type != plane::common::MessageType::TaskInfo &&
        envelope.type != plane::common::MessageType::Command) {
        return;
    }
    if (envelope.type == plane::common::MessageType::PodCommand) {
        handle_pod_command(envelope, incoming);
        return;
    }
    handle_envelope(envelope, incoming);
}

void CommunicationModule::handle_pod_command(const plane::common::Message& envelope, const IncomingMessage& incoming) {
    if (!incoming.unicast || !running_) {
        return;
    }
    if (!is_valid_agent_id(envelope.senderId) || envelope.messageId.empty()) {
        report_error("PodCommand 的 senderId 或 messageId 无效");
        return;
    }
    plane::common::PodCommand command;
    std::string error;
    if (!from_payload(envelope.payload, command, error)) {
        report_error("PodCommand 解码失败: " + error);
        return;
    }
    if (command.type == plane::common::PodCommandType::SetRate) {
        if (camera_) {
            camera_->submit_command(command, incoming.received_at);
        }
        return;
    }
    const auto id = std::make_pair(envelope.senderId, envelope.messageId);
    if (std::find(recent_pod_commands_.begin(), recent_pod_commands_.end(), id) == recent_pod_commands_.end()) {
        if (recent_pod_commands_.size() == kRecentPodCommandLimit) {
            recent_pod_commands_.pop_front();
        }
        recent_pod_commands_.push_back(id);
        if (camera_) {
            camera_->submit_command(command, incoming.received_at);
        }
    }
    send_ack(envelope.messageId);
}

bool CommunicationModule::remember_flight_control(const plane::common::Message& envelope) {
    const auto id = std::make_pair(envelope.senderId, envelope.messageId);
    if (std::find(recent_flight_controls_.begin(), recent_flight_controls_.end(), id) != recent_flight_controls_.end()) {
        return false;
    }
    if (recent_flight_controls_.size() == kRecentFlightControlLimit) {
        recent_flight_controls_.pop_front();
    }
    recent_flight_controls_.push_back(id);
    return true;
}

void CommunicationModule::handle_envelope(const plane::common::Message& envelope, const IncomingMessage& incoming) {
    std::string error;
    switch (envelope.type) {
        case plane::common::MessageType::TaskInfo: {
            plane::common::TaskInfo value;
            if (!from_payload(envelope.payload, value, error)) {
                report_error("TaskInfo 解码失败: " + error);
                return;
            }
            if (remember_flight_control(envelope)) {
                event_bus_.publish(events::kTaskInfoReceived,
                                   ReceivedControl<plane::common::TaskInfo>{std::move(value), incoming.received_at});
            }
            send_ack(envelope.messageId);
            break;
        }
        case plane::common::MessageType::Command: {
            plane::common::Command value;
            if (!from_payload(envelope.payload, value, error)) {
                report_error("Command 解码失败: " + error);
                return;
            }
            if (value.type == plane::common::CommandType::SelfCheck &&
                (!incoming.unicast || !is_valid_agent_id(envelope.senderId) || envelope.messageId.empty())) {
                return;
            }
            if (remember_flight_control(envelope)) {
                event_bus_.publish(events::kCommandReceived,
                                   ReceivedControl<plane::common::Command>{std::move(value), incoming.received_at});
            }
            send_ack(envelope.messageId);
            break;
        }
        case plane::common::MessageType::SystemParam: {
            plane::common::SystemParam value;
            if (!from_payload(envelope.payload, value, error)) {
                report_error("SystemParam 解码失败: " + error);
                return;
            }
            event_bus_.publish(events::kSystemParamReceived, value);
            break;
        }
        case plane::common::MessageType::GcsTarget: {
            plane::common::GcsTarget value;
            if (!from_payload(envelope.payload, value, error)) {
                report_error("GcsTarget 解码失败: " + error);
                return;
            }
            event_bus_.publish(events::kGcsTargetReceived, value);
            break;
        }
        case plane::common::MessageType::VehicleState: {
            plane::common::VehicleState value;
            if (!from_payload(envelope.payload, value, error)) {
                report_error("VehicleState 解码失败: " + error);
                return;
            }
            state_store_.update_peer_state(value);
            break;
        }
        case plane::common::MessageType::AgentInfo: {
            plane::common::AgentInfo value;
            if (!from_payload(envelope.payload, value, error)) {
                report_error("AgentInfo 解码失败: " + error);
                return;
            }
            if (value.agentId != envelope.senderId || envelope.messageId.empty()) {
                report_error("AgentInfo 的 agentId 或 messageId 无效");
                return;
            }
            SPDLOG_INFO("收到 AgentInfo: agentId={} agentType={}", value.agentId,
                        value.agentType == plane::common::AgentType::Vehicle ? "Vehicle" : "GroundStation");
            event_bus_.publish(events::kAgentInfoReceived, value);
            break;
        }
        case plane::common::MessageType::Ack: {
            handle_ack(envelope);
            break;
        }
        default: {
            SPDLOG_WARN("忽略未处理的消息类型: {}", message_type_to_string(envelope.type));
            break;
        }
    }
}

void CommunicationModule::handle_ack(const plane::common::Message& envelope) {
    plane::common::Ack ack;
    std::string error;
    if (!from_payload(envelope.payload, ack, error)) {
        report_error("Ack 解码失败: " + error);
        return;
    }
    std::lock_guard<std::mutex> lock(pending_mutex_);
    if (pending_.erase(ack.ackId) > 0) {
        SPDLOG_DEBUG("收到确认消息: ackId={}", ack.ackId);
    }
}

bool CommunicationModule::send_message(const std::string& topic, const OutgoingMessage& message) {
    plane::common::Message envelope;
    std::string error;
    if (!make_message(config_.plane_id, message, envelope, error)) {
        report_error("消息编码失败: " + error);
        return false;
    }
    const std::string wire = encode_envelope(envelope);
    if (!transport_.put(topic, wire, error)) {
        report_error("发送失败: " + error);
        return false;
    }
    if (envelope.type == plane::common::MessageType::PodState) {
        SPDLOG_DEBUG("已上报 PodState: payload={}", envelope.payload);
    }
    // 发往地面站的消息一律尽力发送，不做可靠重试；其余链路按消息类型决定。
    const bool reliable = topic != std::string(plane::common::topic_sendToStation) && is_reliable(envelope.type);
    if (reliable) {
        PendingMessage pending;
        pending.wire = wire;
        pending.topic = topic;
        pending.deadline_ms = now_ms() + config_.comm_ack_timeout_ms;
        std::lock_guard<std::mutex> lock(pending_mutex_);
        pending_[envelope.messageId] = std::move(pending);
    }
    return true;
}

bool CommunicationModule::send_ack(const std::string& message_id) {
    return sendToStation(plane::common::Ack{message_id});
}

void CommunicationModule::report_states() {
    const std::int64_t now = now_ms();
    if (now - last_report_ms_ < config_.state_report_period_ms) {
        return;
    }
    last_report_ms_ = now;
    sendToAll(state_store_.own_state());
    sendToStation(task_state_provider_.current_task_state());
}

void CommunicationModule::check_pending() {
    const std::int64_t now = now_ms();
    std::vector<PendingMessage> resend;
    std::vector<std::string> expired;
    {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        for (auto it = pending_.begin(); it != pending_.end();) {
            if (now < it->second.deadline_ms) {
                ++it;
                continue;
            }
            if (it->second.attempts < config_.comm_ack_max_retries) {
                it->second.attempts += 1;
                it->second.deadline_ms = now + config_.comm_ack_timeout_ms;
                resend.push_back(it->second);
                ++it;
            } else {
                expired.push_back(it->first + " -> " + it->second.topic);
                it = pending_.erase(it);
            }
        }
    }
    for (const auto& pending : resend) {
        std::string error;
        if (transport_.put(pending.topic, pending.wire, error)) {
            SPDLOG_WARN("可靠消息重试: topic={} attempts={}", pending.topic, pending.attempts);
        } else {
            report_error("重试发送失败: " + error);
        }
    }
    for (const auto& item : expired) {
        report_error("可靠消息确认超时: " + item);
    }
}

void CommunicationModule::report_error(const std::string& detail) const {
    CommunicationError event;
    event.detail = detail;
    event_bus_.publish(events::kError, event);
}

}  // namespace plane::communication

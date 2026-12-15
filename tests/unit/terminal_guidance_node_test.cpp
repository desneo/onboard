#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "core/config.h"
#include "flight_control/flight_control_api.h"
#include "state/state_store_api.h"
#include "task/nodes/terminal_guidance_node.h"

namespace {

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

class FakeFlightControl final : public plane::flight_control::FlightControlApi {
   public:
    std::optional<plane::flight_control::TerminalGuidanceStatus> terminal_status;
    plane::flight_control::FlightStatus status = []() {
        plane::flight_control::FlightStatus s;
        s.connected = true;
        s.flight_mode = "Offboard";
        s.link_generation = 1;
        return s;
    }();
    int start_calls = 0;
    std::uint64_t last_start_link_generation = 0;

    bool arm(std::string&) override { return true; }
    bool disarm(std::string&) override { return true; }
    bool takeoff(float, std::string&) override { return true; }
    bool land(std::string&) override { return true; }
    bool return_to_launch(std::string&) override { return true; }
    bool hold(std::string&) override { return true; }
    bool stop_motor(std::string&) override { return true; }
    bool goto_waypoint(const plane::common::GeoPoint&, std::string&) override { return true; }
    bool execute_route(const std::vector<plane::common::GeoPoint>&, std::string&) override { return true; }
    bool set_ned_velocity(const plane::common::NedVelocity&, std::string&) override { return true; }
    bool set_ned_velocity_acceleration(const plane::common::VelocityCommand&, double,
                                       std::string&) override { return true; }
    bool set_attitude(const plane::flight_control::AttitudeSetpoint&, std::string&) override { return true; }
    bool get_cached_flight_control_params(plane::flight_control::FlightControlParams&, std::string&) const override {
        return true;
    }
    std::optional<plane::flight_control::TerminalGuidanceStatus> terminal_guidance_status() const override {
        return terminal_status;
    }
    bool start_terminal_guidance(std::uint64_t expected_link_generation, std::string&) override {
        ++start_calls;
        last_start_link_generation = expected_link_generation;
        return true;
    }
    void clear_offboard() override {}
    std::string link_state() const override { return status.connected ? "connected" : "disconnected"; }
    plane::flight_control::FlightStatus flight_status() const override { return status; }
};

class FakeStateStore final : public plane::state::StateStoreApi {
   public:
    plane::common::VehicleState own_state() const override { return {}; }
    std::vector<plane::common::VehicleState> peer_states() const override { return {}; }
    bool peer_state(const std::string&, plane::common::VehicleState&) const override { return false; }
    plane::state::GcsLinkState gcs_link() const override { return {}; }
    void update_own_state(const plane::common::VehicleState&) override {}
    void update_peer_state(const plane::common::VehicleState&) override {}
    void set_gcs_link_connected(bool) override {}
};

plane::flight_control::TerminalGuidanceStatus status(plane::flight_control::TerminalGuidanceState state,
                                                     bool ready = true) {
    plane::flight_control::TerminalGuidanceStatus value;
    value.ready = ready;
    value.ready_msg = ready ? 0x0F : 0;
    value.state = state;
    value.link_generation = 1;
    value.received_at = std::chrono::steady_clock::now();
    return value;
}

BT::NodeConfig node_config() {
    BT::NodeConfig config;
    config.blackboard = BT::Blackboard::create();
    return config;
}

void test_start_and_retry() {
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    FakeFlightControl flight;
    FakeStateStore states;
    flight.terminal_status = status(plane::flight_control::TerminalGuidanceState::NotStarted);
    auto bt_config = node_config();
    plane::task::TerminalGuidanceNode node("TerminalGuidance", bt_config, &flight, &states, &config);
    require(node.executeTick() == BT::NodeStatus::RUNNING && flight.start_calls == 1,
            "末制导节点首次 tick 应下发 Start");
    require(flight.last_start_link_generation == 1, "Start 必须绑定触发交班的飞控连接代次");
    std::this_thread::sleep_for(std::chrono::milliseconds(55));
    flight.terminal_status = status(plane::flight_control::TerminalGuidanceState::NotStarted);
    require(node.executeTick() == BT::NodeStatus::RUNNING && flight.start_calls == 2,
            "末制导未开始时应按 50 ms 重发 Start");
    flight.terminal_status = status(plane::flight_control::TerminalGuidanceState::Striking);
    require(node.executeTick() == BT::NodeStatus::RUNNING, "Striking 应保持节点运行");
    flight.terminal_status = status(plane::flight_control::TerminalGuidanceState::Striking);
    require(node.executeTick() == BT::NodeStatus::RUNNING, "持续 Striking 时节点不得自行完成");
}

void test_failed_state() {
    plane::core::AppConfig config;
    FakeFlightControl flight;
    FakeStateStore states;
    flight.terminal_status = status(plane::flight_control::TerminalGuidanceState::Failed);
    auto bt_config = node_config();
    plane::task::TerminalGuidanceNode node("TerminalGuidance", bt_config, &flight, &states, &config);
    require(node.executeTick() == BT::NodeStatus::FAILURE, "Failed 应使节点失败");
    bool retryable = false;
    require(bt_config.blackboard->get(plane::task::FlightActionNode::kFailureRetryable, retryable) && retryable,
            "飞控上报 Failed 应标记为可重攻失败");
}

void test_start_and_status_timeouts() {
    plane::core::AppConfig config;
    config.px4_terminal_start_timeout_ms = 2;
    config.px4_terminal_status_timeout_ms = 2;
    FakeStateStore states;

    FakeFlightControl start_flight;
    start_flight.terminal_status = status(plane::flight_control::TerminalGuidanceState::NotStarted);
    auto start_config = node_config();
    plane::task::TerminalGuidanceNode start_node("TerminalGuidance", start_config, &start_flight, &states, &config);
    require(start_node.executeTick() == BT::NodeStatus::RUNNING, "启动超时场景未进入运行");
    std::this_thread::sleep_for(std::chrono::milliseconds(4));
    require(start_node.executeTick() == BT::NodeStatus::FAILURE, "超过 start_timeout_ms 后应失败");
    bool start_retryable = false;
    require(start_config.blackboard->get(plane::task::FlightActionNode::kFailureRetryable, start_retryable) &&
                start_retryable,
            "start_timeout_ms 启动超时应标记为可重攻失败");

    FakeFlightControl status_flight;
    status_flight.terminal_status = status(plane::flight_control::TerminalGuidanceState::Striking);
    auto running_config = node_config();
    plane::task::TerminalGuidanceNode running_node("TerminalGuidance", running_config, &status_flight, &states, &config);
    require(running_node.executeTick() == BT::NodeStatus::RUNNING, "状态超时场景未进入 Striking");
    std::this_thread::sleep_for(std::chrono::milliseconds(4));
    require(running_node.executeTick() == BT::NodeStatus::FAILURE, "超过 status_timeout_ms 后应失败");
    bool status_retryable = true;
    require(running_config.blackboard->get(plane::task::FlightActionNode::kFailureRetryable, status_retryable) &&
                !status_retryable,
            "status_timeout_ms 断流超时不得标记为可重攻失败");
}

void test_stop_confirmation_requires_new_status() {
    const auto stop_sent_at = std::chrono::steady_clock::now();
    auto old_status = status(plane::flight_control::TerminalGuidanceState::NotStarted);
    old_status.received_at = stop_sent_at - std::chrono::milliseconds(1);
    require(!plane::flight_control::terminal_guidance_stop_confirmed(old_status, stop_sent_at),
            "Stop 前缓存的 NotStarted 不得作为停止确认");

    auto new_status = status(plane::flight_control::TerminalGuidanceState::NotStarted);
    new_status.received_at = stop_sent_at + std::chrono::milliseconds(1);
    require(plane::flight_control::terminal_guidance_stop_confirmed(new_status, stop_sent_at),
            "Stop 后收到的 NotStarted 应确认停止完成");
    require(!plane::flight_control::terminal_guidance_stop_confirmed(new_status, stop_sent_at, true, false),
            "清理前已经是 NotStarted 时不得用同状态周期帧提前结束 Stop 重发");
    require(plane::flight_control::terminal_guidance_stop_confirmed(new_status, stop_sent_at, true, true),
            "观察到非 NotStarted 后的新 NotStarted 应确认停止完成");

    auto striking = status(plane::flight_control::TerminalGuidanceState::Striking);
    striking.received_at = stop_sent_at + std::chrono::milliseconds(1);
    require(!plane::flight_control::terminal_guidance_stop_confirmed(striking, stop_sent_at),
            "Stop 后的 Striking 不得作为停止确认");
}

void test_status_must_belong_to_current_link() {
    auto current = status(plane::flight_control::TerminalGuidanceState::NotStarted);
    current.link_generation = 7;
    require(plane::flight_control::terminal_guidance_status_belongs_to_link(current, 7),
            "当前连接代次的状态应被接受");
    require(!plane::flight_control::terminal_guidance_status_belongs_to_link(current, 8),
            "断链重连后不得接受旧连接代次的状态");
}

void test_disconnect_or_link_generation_change_fails() {
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    FakeStateStore states;

    {
        FakeFlightControl flight;
        flight.terminal_status = status(plane::flight_control::TerminalGuidanceState::Striking);
        auto bt_config = node_config();
        plane::task::TerminalGuidanceNode node("TerminalGuidance", bt_config, &flight, &states, &config);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Striking 应进入运行");
        flight.status.connected = false;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "飞控断链后末制导节点必须立即失败");
        bool retryable = true;
        require(bt_config.blackboard->get(plane::task::FlightActionNode::kFailureRetryable, retryable) && !retryable,
                "飞控断链不得标记为可重攻失败");
    }
    {
        FakeFlightControl flight;
        flight.terminal_status = status(plane::flight_control::TerminalGuidanceState::Striking);
        auto bt_config = node_config();
        plane::task::TerminalGuidanceNode node("TerminalGuidance", bt_config, &flight, &states, &config);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Striking 应进入运行");
        flight.status.link_generation = 2;
        flight.terminal_status->link_generation = 2;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "飞控连接代次变化后末制导节点必须立即失败");
        bool retryable = true;
        require(bt_config.blackboard->get(plane::task::FlightActionNode::kFailureRetryable, retryable) && !retryable,
                "飞控连接代次变化不得标记为可重攻失败");
    }
}

}  // namespace

int main() {
    test_start_and_retry();
    test_failed_state();
    test_start_and_status_timeouts();
    test_stop_confirmation_requires_new_status();
    test_status_must_belong_to_current_link();
    test_disconnect_or_link_generation_change_fails();
    return 0;
}

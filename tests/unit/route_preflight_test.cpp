#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include <cmath>
#include <cstdint>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/system_param_api.h"
#include "state/state_store_api.h"
#include "task/command_tree_plan.h"
#include "task/nodes/adjust_height_node.h"
#include "task/nodes/takeoff_node.h"

namespace {

std::int64_t test_now_ms = 1000;

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void run_ticks(BT::TreeNode& node, int count) {
    for (int i = 0; i < count; ++i) {
        require(node.executeTick() == BT::NodeStatus::RUNNING, "节点应保持运行");
    }
}

class FakeFlightControl final : public plane::flight_control::FlightControlApi {
   public:
    plane::flight_control::FlightStatus status;
    plane::common::NedVelocity last_velocity;
    plane::common::GeoPoint last_waypoint;
    int velocity_calls = 0;
    int clear_calls = 0;
    int waypoint_calls = 0;
    int hold_calls = 0;
    float takeoff_height_m = 0.0F;

    bool arm(std::string&) override { return true; }
    bool disarm(std::string&) override { return true; }
    bool takeoff(float height_m, std::string&) override {
        takeoff_height_m = height_m;
        return true;
    }
    bool land(std::string&) override { return true; }
    bool return_to_launch(std::string&) override { return true; }
    bool hold(std::string&) override {
        ++hold_calls;
        return true;
    }
    bool stop_motor(std::string&) override { return true; }
    bool goto_waypoint(const plane::common::GeoPoint& point, std::string&) override {
        last_waypoint = point;
        ++waypoint_calls;
        status.mission_current = 0;
        status.mission_total = 1;
        return true;
    }
    bool execute_route(const std::vector<plane::common::GeoPoint>&, std::string&) override { return true; }
    bool set_ned_velocity(const plane::common::NedVelocity& velocity, std::string&) override {
        last_velocity = velocity;
        ++velocity_calls;
        return true;
    }
    bool set_ned_velocity_acceleration(const plane::common::VelocityCommand&, double,
                                       std::string&) override { return false; }
    bool set_attitude(const plane::flight_control::AttitudeSetpoint&, std::string&) override { return false; }
    bool get_cached_flight_control_params(plane::flight_control::FlightControlParams&, std::string&) const override {
        return false;
    }
    void clear_offboard() override { ++clear_calls; }
    std::string link_state() const override { return "connected"; }
    plane::flight_control::FlightStatus flight_status() const override { return status; }
};

class FakeStateStore final : public plane::state::StateStoreApi {
   public:
    plane::common::VehicleState state;

    plane::common::VehicleState own_state() const override { return state; }
    std::vector<plane::common::VehicleState> peer_states() const override { return {}; }
    bool peer_state(const std::string&, plane::common::VehicleState&) const override { return false; }
    plane::state::GcsLinkState gcs_link() const override { return {}; }
    void update_own_state(const plane::common::VehicleState& value) override { state = value; }
    void update_peer_state(const plane::common::VehicleState&) override {}
    void set_gcs_link_connected(bool) override {}
};

class FakeSystemParam final : public plane::core::SystemParamApi {
   public:
    plane::common::SystemParam value;

    plane::common::SystemParam current() const override { return value; }
};

void route_tree_depends_on_flight_state() {
    plane::flight_control::FlightStatus status;
    require(plane::task::command_node_names(plane::common::CommandType::Route, status) ==
                std::vector<std::string>({"Arm", "Takeoff", "AdjustHeight", "Mission"}),
            "未解锁且未起飞的航线节点错误");

    status.armed = true;
    require(plane::task::command_node_names(plane::common::CommandType::Route, status) ==
                std::vector<std::string>({"Takeoff", "AdjustHeight", "Mission"}),
            "已解锁但未起飞的航线节点错误");

    status.in_air = true;
    require(plane::task::command_node_names(plane::common::CommandType::Route, status) ==
                std::vector<std::string>({"AdjustHeight", "Mission"}),
            "已起飞的航线节点错误");
}

void anti_uav_tree_depends_on_flight_state() {
    plane::flight_control::FlightStatus status;
    require(plane::task::anti_uav_node_names(status) ==
                std::vector<std::string>({"Arm", "Takeoff", "WaitTarget", "Midcourse", "TerminalGuidance"}),
            "未解锁且未起飞的 AntiUav 节点错误");
    status.armed = true;
    require(plane::task::anti_uav_node_names(status) ==
                std::vector<std::string>({"Takeoff", "WaitTarget", "Midcourse", "TerminalGuidance"}),
            "已解锁但未起飞的 AntiUav 节点错误");
    status.in_air = true;
    require(plane::task::anti_uav_node_names(status) ==
                std::vector<std::string>({"WaitTarget", "Midcourse", "TerminalGuidance"}),
            "已起飞的 AntiUav 节点错误");
}

void height_adjust_uses_relative_height(std::ostringstream& output) {
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    config.bt_height_adjust_tolerance_m = 1.0;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Route;
    context.waypoints.resize(1);
    context.waypoints.front().height = 20.0F;
    // 海拔目标刻意低于当前海拔；若误用 altitude，控制方向会与相对高度相反。
    context.waypoints.front().altitude = 90.0F;
    FakeFlightControl flight;
    flight.status.connected = true;
    flight.status.armed = true;
    flight.status.in_air = true;
    flight.status.flight_mode = "Mission";
    flight.status.link_generation = 1;
    FakeStateStore states;
    states.state.geoPos.latitude = 32.217857;
    states.state.geoPos.longitude = 119.105878;
    states.state.geoPos.height = 5.0F;
    states.state.geoPos.altitude = 105.0F;
    states.state.flightMode = "Hold";
    states.state.fcLinkState = "connected";
    plane::task::AdjustHeightNode node("AdjustHeight", BT::NodeConfig{}, &flight, &states, &config, &context);

    require(node.executeTick() == BT::NodeStatus::RUNNING, "相对高度调整应进入运行状态");
    require(flight.waypoint_calls == 1, "高度调整应只下发一个临时航点");
    require(flight.velocity_calls == 0, "高度调整不得使用 Offboard 速度控制");
    require(std::fabs(flight.last_waypoint.latitude - states.state.geoPos.latitude) < 0.0000001,
            "临时航点应使用当前位置纬度");
    require(std::fabs(flight.last_waypoint.longitude - states.state.geoPos.longitude) < 0.0000001,
            "临时航点应使用当前位置经度");
    require(std::fabs(flight.last_waypoint.height - 20.0F) < 0.001F, "临时航点应使用首航点相对高度");
    require(std::fabs(flight.last_waypoint.altitude - 105.0F) < 0.001F, "构造临时航点时不得把首航点海拔当成相对高度");

    run_ticks(node, 99);
    require(output.str().find("节点 AdjustHeight 运行中，geoPos.height=5.0 target_relative_height_m_=20.0\n") !=
                std::string::npos,
            "高度调整进度应输出当前相对高度和目标相对高度");

    states.state.geoPos.height = 19.2F;
    states.state.geoPos.altitude = 119.2F;
    states.state.flightMode = "Mission";
    flight.status.flight_mode = "Mission";
    flight.status.mission_current = 1;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "临时航点完成后应等待退出 Mission");
    states.state.flightMode = "Hold";
    flight.status.flight_mode = "Hold";
    require(node.executeTick() == BT::NodeStatus::SUCCESS, "退出临时 Mission 后高度调整应完成");
}

void height_adjust_supports_descent_and_halt() {
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Route;
    context.waypoints.resize(1);
    context.waypoints.front().height = 20.0F;
    FakeFlightControl flight;
    flight.status.connected = true;
    flight.status.armed = true;
    flight.status.in_air = true;
    flight.status.flight_mode = "Mission";
    flight.status.link_generation = 1;
    FakeStateStore states;
    states.state.geoPos.latitude = 32.217857;
    states.state.geoPos.longitude = 119.105878;
    states.state.geoPos.height = 30.0F;
    plane::task::AdjustHeightNode node("AdjustHeight", BT::NodeConfig{}, &flight, &states, &config, &context);

    require(node.executeTick() == BT::NodeStatus::RUNNING, "下降调整应进入运行状态");
    require(std::fabs(flight.last_waypoint.height - 20.0F) < 0.001F, "下降也应使用目标相对高度航点");
    node.haltNode();
    // 外部中止切 Hold 统一由 TaskExecutionEngine::cleanup_control_for() 按 AbortMode 决策，避免节点重复或误发 Hold。
    require(flight.hold_calls == 0, "高度调整节点 onHalted 仅复位节点状态，不自行下发 Hold");
}

void height_adjust_timeout_stops_temporary_mission() {
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    config.bt_node_timeout_ms = 1000;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Route;
    context.waypoints.resize(1);
    context.waypoints.front().height = 20.0F;
    FakeFlightControl flight;
    flight.status.connected = true;
    flight.status.armed = true;
    flight.status.in_air = true;
    flight.status.flight_mode = "Mission";
    flight.status.link_generation = 1;
    FakeStateStore states;
    states.state.geoPos.height = 5.0F;
    plane::task::AdjustHeightNode node("AdjustHeight", BT::NodeConfig{}, &flight, &states, &config, &context);

    require(node.executeTick() == BT::NodeStatus::RUNNING, "超时测试应先进入运行状态");
    test_now_ms += 1000;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "高度调整达到 bt_node_timeout_ms 时仍应运行");
    ++test_now_ms;
    require(node.executeTick() == BT::NodeStatus::FAILURE, "高度调整超过 bt_node_timeout_ms 后应失败");
    require(flight.hold_calls == 1, "高度调整超时后应切换 Hold 停止临时任务");
}


void height_adjust_reports_in_air_loss(std::ostringstream& output) {
    output.str({});
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Route;
    context.waypoints.resize(1);
    context.waypoints.front().height = 20.0F;
    FakeFlightControl flight;
    flight.status.connected = true;
    flight.status.armed = true;
    flight.status.in_air = true;
    flight.status.flight_mode = "Mission";
    flight.status.link_generation = 1;
    FakeStateStore states;
    states.state.geoPos.height = 5.0F;
    BT::NodeConfig node_config;
    node_config.blackboard = BT::Blackboard::create();
    plane::task::AdjustHeightNode node("AdjustHeight", node_config, &flight, &states, &config, &context);
    require(node.executeTick() == BT::NodeStatus::RUNNING, "离地状态丢失测试未启动");
    flight.status.in_air = false;
    require(node.executeTick() == BT::NodeStatus::FAILURE, "离地状态丢失应结束高度调整");
    std::string detail;
    require(node_config.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                detail == "调整高度期间飞机离地状态丢失", "高度调整失败的业务根因未传给执行引擎");
    const auto messages = output.str();
    require(messages.find(detail) != std::string::npos &&
                messages.find("节点 AdjustHeight 执行失败\n") != std::string::npos &&
                messages.find("tick_count") == std::string::npos,
            "失败日志应保留业务根因并移除 tick 次数");
}

void height_adjust_detects_mission_anomalies() {
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    config.bt_mission_start_timeout_ms = 3000;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Route;
    context.waypoints.resize(1);
    context.waypoints.front().height = 20.0F;

    // 1. 启动超时未进入 Mission，不主动发 Hold，附带飞控 STATUSTEXT
    {
        test_now_ms = 1000;
        FakeFlightControl flight;
        flight.status.connected = true;
        flight.status.armed = true;
        flight.status.in_air = true;
        flight.status.flight_mode = "Hold";
        flight.status.link_generation = 1;
        FakeStateStore states;
        states.state.geoPos.height = 5.0F;
        states.state.flightMode = "Hold";
        BT::NodeConfig node_config;
        node_config.blackboard = BT::Blackboard::create();
        plane::task::AdjustHeightNode node("AdjustHeight", node_config, &flight, &states, &config, &context);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "高度调整启动后等待进入 Mission");
        flight.status.last_alert_status_text_type = "Critical";
        flight.status.last_alert_status_text = "Switching to Mission is currently not available";
        flight.status.last_alert_status_text_ms = 1020;
        test_now_ms = 4000;
        require(node.executeTick() == BT::NodeStatus::RUNNING, "恰好达到启动超时阈值时仍等待");
        test_now_ms = 4001;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "超过启动超时仍未进入 Mission 应失败");
        require(flight.hold_calls == 0, "未进入 Mission 时失败不得下发 Hold");
        std::string detail;
        require(node_config.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                    detail.find("调整高度启动异常") != std::string::npos &&
                    detail.find("Switching to Mission is currently not available") != std::string::npos,
                "高度调整启动异常详情缺失");
    }

    // 2. 进入 Mission 后异常切入 ReturnToLaunch，不得下发 Hold 覆盖 Failsafe
    {
        test_now_ms = 1000;
        FakeFlightControl flight;
        flight.status.connected = true;
        flight.status.armed = true;
        flight.status.in_air = true;
        flight.status.flight_mode = "Mission";
        flight.status.link_generation = 1;
        FakeStateStore states;
        states.state.geoPos.height = 5.0F;
        BT::NodeConfig node_config;
        node_config.blackboard = BT::Blackboard::create();
        plane::task::AdjustHeightNode node("AdjustHeight", node_config, &flight, &states, &config, &context);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "高度调整进入 Mission");
        flight.status.flight_mode = "ReturnToLaunch";
        require(node.executeTick() == BT::NodeStatus::FAILURE, "高度调整切入 RTL 应立即失败");
        require(flight.hold_calls == 0, "异常退出到 RTL 时不得下发 Hold 覆盖返航");
    }

    // 3. 临时航点结束切回 Hold 但高度未达容差，等待稳定窗口后失败
    {
        test_now_ms = 1000;
        FakeFlightControl flight;
        flight.status.connected = true;
        flight.status.armed = true;
        flight.status.in_air = true;
        flight.status.flight_mode = "Mission";
        flight.status.link_generation = 1;
        FakeStateStore states;
        states.state.geoPos.height = 10.0F;
        BT::NodeConfig node_config;
        node_config.blackboard = BT::Blackboard::create();
        plane::task::AdjustHeightNode node("AdjustHeight", node_config, &flight, &states, &config, &context);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "启动高度调整");
        flight.status.mission_current = 1;
        flight.status.flight_mode = "Hold";
        require(node.executeTick() == BT::NodeStatus::RUNNING, "临时航点刚结束允许高度遥测短暂稳定");
        test_now_ms += 2001;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "高度持续未达目标应失败");
        std::string detail;
        require(node_config.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                    detail.find("相对高度未达目标") != std::string::npos,
                "高度未达目标详情缺失");
    }
}

void takeoff_waits_for_hold_after_in_air() {
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    require(config.bt_node_timeout_ms == 600000, "全局节点默认超时应为 600000 ms");
    plane::task::CommandContext context;
    context.takeoffHeight_m = 20.0F;
    FakeFlightControl flight;
    flight.status.connected = true;
    flight.status.link_generation = 1;
    flight.status.flight_mode = "Hold";
    FakeStateStore states;
    states.state.geoPos.height = 19.5F;
    FakeSystemParam params;
    params.value.safeHeight_m = 10.0;
    plane::task::TakeoffNode node("Takeoff", BT::NodeConfig{}, &flight, &states, &config, &params, &context);

    require(node.executeTick() == BT::NodeStatus::RUNNING, "起飞下发前处于 Hold 且未进入 Takeoff 时不得完成");
    require(std::fabs(flight.takeoff_height_m - 20.0F) < 0.001F, "应下发上下文中的起飞高度");

    flight.status.flight_mode = "Takeoff";
    flight.status.in_air = true;
    flight.status.on_ground = false;
    flight.status.landed_in_air = false;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "TakingOff 过渡态且仍在 Takeoff 模式时不得完成");

    flight.status.landed_in_air = true;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "未切换回 Hold 模式前不得完成");

    // 即使高度估计偏低，只要从 Takeoff 切回 Hold 且确认在空中即完成。
    states.state.geoPos.height = 12.0F;
    flight.status.flight_mode = "Hold";
    require(node.executeTick() == BT::NodeStatus::SUCCESS, "进入空中后由 Takeoff 切回 Hold 应完成");
}

void takeoff_uses_configured_timeout() {
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    config.bt_node_timeout_ms = 5000;
    plane::task::CommandContext context;
    context.takeoffHeight_m = 20.0F;
    FakeFlightControl flight;
    flight.status.connected = true;
    flight.status.link_generation = 1;
    flight.status.flight_mode = "Takeoff";
    flight.status.in_air = true;
    flight.status.landed_in_air = false;
    FakeStateStore states;
    FakeSystemParam params;
    plane::task::TakeoffNode node("Takeoff", BT::NodeConfig{}, &flight, &states, &config, &params, &context);

    require(node.executeTick() == BT::NodeStatus::RUNNING, "起飞超时测试应先进入运行状态");
    test_now_ms += 4000;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "未超过 bt_node_timeout_ms 前不得超时");
    test_now_ms += 1500;
    require(node.executeTick() == BT::NodeStatus::FAILURE, "超过 bt_node_timeout_ms 后起飞节点应超时失败");
}

void takeoff_logs_current_altitudes(std::ostringstream& output) {
    output.str({});
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Takeoff;
    context.takeoffHeight_m = 20.0F;
    FakeFlightControl flight;
    flight.status.connected = true;
    flight.status.flight_mode = "Takeoff";
    flight.status.in_air = true;
    FakeStateStore states;
    states.state.fcLinkState = "connected";
    states.state.geoPos = plane::common::GeoPoint{0.0, 0.0, 56.74F, 12.34F};
    FakeSystemParam params;
    plane::task::TakeoffNode node("Takeoff", BT::NodeConfig{}, &flight, &states, &config, &params, &context,
                                 /*log_position_progress=*/true);

    run_ticks(node, 99);
    require(output.str().empty(), "前 99 次 tick 不应输出起飞进度日志");
    run_ticks(node, 1);
    const auto first_progress = output.str();
    require(first_progress == "节点 Takeoff 运行中，geoPos.height=12.3 geoPos.altitude=56.7\n",
            "起飞进度应从同一份遥测输出相对高度和海拔，保留一位小数");
    run_ticks(node, 99);
    require(output.str() == first_progress, "第 200 次 tick 前不应重复输出起飞进度");

    states.state.geoPos = plane::common::GeoPoint{};
    run_ticks(node, 1);
    require(output.str().find("geoPos.height=0.0 geoPos.altitude=0.0") != std::string::npos,
            "下一周期应输出更新后的遥测，并接受有效的零高度");

    states.state.fcLinkState = "disconnected";
    run_ticks(node, 100);
    require(output.str().find("节点 Takeoff 运行中，位置遥测不可用") != std::string::npos,
            "本机状态显示飞控断连时应提示位置遥测不可用");

    states.state.fcLinkState = "connected";
    states.state.geoPos = plane::common::GeoPoint{0.0, 0.0, 64.64F, 20.24F};
    flight.status.flight_mode = "Hold";
    flight.status.landed_in_air = true;
    require(node.executeTick() == BT::NodeStatus::SUCCESS, "通常的起飞完成条件应保持不变");
    const auto messages = output.str();
    const auto completed = messages.find("起飞完成");
    require(completed != std::string::npos &&
                messages.find("geoPos.height=20.2 geoPos.altitude=64.6", completed) != std::string::npos,
            "起飞完成日志应包含最新相对高度和海拔");
    require(messages.find("elapsed_ms") == std::string::npos && messages.find("tick_count") == std::string::npos,
            "起飞运行和完成日志应省略耗时和 tick 次数");
}

}  // namespace

namespace plane::core {
std::int64_t now_ms() { return test_now_ms; }
}  // namespace plane::core

int main() {
    std::ostringstream output;
    const auto previous_logger = spdlog::default_logger();
    auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(output);
    auto logger = std::make_shared<spdlog::logger>("route_preflight", sink);
    logger->set_pattern("%v");
    logger->set_level(spdlog::level::info);
    spdlog::set_default_logger(logger);
    try {
        route_tree_depends_on_flight_state();
        anti_uav_tree_depends_on_flight_state();
        height_adjust_uses_relative_height(output);
        height_adjust_supports_descent_and_halt();
        height_adjust_timeout_stops_temporary_mission();
        height_adjust_reports_in_air_loss(output);
        height_adjust_detects_mission_anomalies();
        takeoff_waits_for_hold_after_in_air();
        takeoff_uses_configured_timeout();
        takeoff_logs_current_altitudes(output);
    } catch (const std::exception& error) {
        spdlog::set_default_logger(previous_logger);
        SPDLOG_ERROR("航线起飞与高度调整测试失败: {}", error.what());
        return 1;
    }
    spdlog::set_default_logger(previous_logger);
    SPDLOG_INFO("航线起飞与高度调整测试通过");
    return 0;
}

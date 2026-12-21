#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include <cstdint>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include "task/nodes/mission_node.h"

namespace {

std::int64_t test_now_ms = 1000;

class FakeFlightControl final : public plane::flight_control::FlightControlApi {
   public:
    plane::flight_control::FlightStatus status;
    bool dispatch_ok = true;
    std::string dispatch_error = "PX4 拒绝航线：Denied";
    int route_calls = 0;
    int waypoint_calls = 0;

    FakeFlightControl() {
        status.connected = true;
        status.armed = true;
        status.in_air = true;
        status.on_ground = false;
        status.flight_mode = "Mission";
        status.link_generation = 1;
    }

    bool arm(std::string&) override { return false; }
    bool disarm(std::string&) override { return false; }
    bool takeoff(float, std::string&) override { return false; }
    bool land(std::string&) override { return false; }
    bool return_to_launch(std::string&) override { return false; }
    bool hold(std::string&) override { return false; }
    bool stop_motor(std::string&) override { return false; }
    bool goto_waypoint(const plane::common::GeoPoint&, std::string& error) override {
        ++waypoint_calls;
        if (!dispatch_ok) error = dispatch_error;
        return dispatch_ok;
    }
    bool execute_route(const std::vector<plane::common::GeoPoint>&, std::string& error) override {
        ++route_calls;
        if (!dispatch_ok) error = dispatch_error;
        return dispatch_ok;
    }
    bool set_ned_velocity(const plane::common::NedVelocity&, std::string&) override { return false; }
    bool set_ned_velocity_acceleration(const plane::common::VelocityCommand&, double,
                                       std::string&) override { return false; }
    bool set_attitude(const plane::flight_control::AttitudeSetpoint&, std::string&) override { return false; }
    bool get_cached_flight_control_params(plane::flight_control::FlightControlParams&, std::string&) const override {
        return false;
    }
    void clear_offboard() override {}
    std::string link_state() const override { return status.connected ? "connected" : "disconnected"; }
    plane::flight_control::FlightStatus flight_status() const override { return status; }
};

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void run_ticks(plane::task::MissionNode& node, int count) {
    for (int i = 0; i < count; ++i) {
        require(node.executeTick() == BT::NodeStatus::RUNNING, "航线应保持运行");
    }
}

void route_waits_until_finished() {
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    config.bt_node_timeout_ms = 30000;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Route;
    context.waypoints.resize(3);
    FakeFlightControl flight;
    plane::task::MissionNode node("Mission", BT::NodeConfig{}, &flight, nullptr, &config, &context);

    require(node.executeTick() == BT::NodeStatus::RUNNING, "航线等待首次进度");
    test_now_ms += 31000;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "航线等待首次进度时不得超时");
    flight.status.mission_total = 3;
    flight.status.mission_current = 1;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "航线超过普通节点超时后继续飞行");
    test_now_ms += 24 * 60 * 60 * 1000;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "航线没有固定执行时限");
    flight.status.mission_current = 3;
    require(node.executeTick() == BT::NodeStatus::SUCCESS, "实际任务进度完成后航线成功");
    require(flight.route_calls == 1, "等待过程中只下发一次航线");
}

void waypoint_keeps_timeout() {
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    config.bt_node_timeout_ms = 30000;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Waypoint;
    context.waypoints.resize(1);
    FakeFlightControl flight;
    flight.status.mission_total = 1;
    BT::NodeConfig node_config;
    node_config.blackboard = BT::Blackboard::create();
    plane::task::MissionNode node("Mission", node_config, &flight, nullptr, &config, &context);

    require(node.executeTick() == BT::NodeStatus::RUNNING, "航点下发后等待完成");
    test_now_ms += 29000;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "航点在超时前保持运行");
    test_now_ms += 2000;
    require(node.executeTick() == BT::NodeStatus::FAILURE, "航点仍遵守普通节点超时");
    require(flight.waypoint_calls == 1 && flight.route_calls == 0, "单航点分发保持不变");
    std::string detail;
    require(node_config.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                detail == "节点 Mission 超时（30000 毫秒）", "节点超时的具体详情没有传给执行引擎");
    node.haltNode();
    flight.status.mission_current = 1;
    require(node.executeTick() == BT::NodeStatus::SUCCESS &&
                node_config.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) && detail.empty(),
            "重新执行时没有清除前次节点失败原因");
}

void route_can_be_halted(std::ostringstream& output) {
    output.str({});
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 2;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Route;
    context.waypoints.resize(2);
    FakeFlightControl flight;
    flight.status.mission_total = 2;
    plane::task::MissionNode node("Mission", BT::NodeConfig{}, &flight, nullptr, &config, &context);
    FakeFlightControl other_flight;
    plane::task::MissionNode other("OtherMission", BT::NodeConfig{}, &other_flight, nullptr, &config, &context);

    run_ticks(node, 1);
    test_now_ms += 60000;
    run_ticks(node, 8);
    run_ticks(other, 1);
    require(output.str().empty(), "节点独立计数，累计墙钟时间和其他节点的 tick 均不触发进度日志");
    const std::string progress = "节点 Mission 等待航点进度遥测\n";
    run_ticks(node, 1);
    require(output.str() == progress, "2 Hz 时第 10 次 tick 应输出进度日志");
    run_ticks(node, 1);
    node.haltNode();
    require(node.status() == BT::NodeStatus::IDLE, "无超时航线仍支持中止");
    output.str({});
    run_ticks(node, 9);
    require(flight.route_calls == 2 && output.str().empty(), "中止后重新启动航线，前 9 次 tick 不输出进度日志");
    run_ticks(node, 1);
    require(output.str() == progress, "重新开始后第 10 次 tick 输出进度日志");
}

void route_dispatch_failure_is_preserved() {
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Route;
    context.waypoints.resize(1);
    FakeFlightControl flight;
    flight.dispatch_ok = false;
    BT::NodeConfig node_config;
    node_config.blackboard = BT::Blackboard::create();
    plane::task::MissionNode node("Mission", node_config, &flight, nullptr, &config, &context);
    require(node.executeTick() == BT::NodeStatus::FAILURE, "取消超时后仍报告飞控分发失败");
    std::string detail;
    require(node_config.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                detail.find("Mission") != std::string::npos && detail.find(flight.dispatch_error) != std::string::npos,
            "飞控派发失败的具体原因没有传给执行引擎");
}

void route_logs_received_waypoint_progress(std::ostringstream& output) {
    output.str({});
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Route;
    context.waypoints.resize(100);
    FakeFlightControl flight;
    // 航线启动后可以先缓存航点总数，收到回调前的 0/100 只是初始值。
    flight.status.mission_total = 100;
    plane::task::MissionNode node("Mission", BT::NodeConfig{}, &flight, nullptr, &config, &context);

    run_ticks(node, 99);
    require(output.str().empty(), "20 Hz 时前 99 次 tick 不应输出航线进度日志");
    run_ticks(node, 1);
    require(output.str() == "节点 Mission 等待航点进度遥测\n", "第 100 次 tick 应提示等待进度遥测");

    flight.status.mission_progress_received = true;
    run_ticks(node, 100);
    require(output.str().find("航线飞行中，航点进度 1/100\n") != std::string::npos,
            "首条有效回调的零基索引 0 应显示为 1/100");

    flight.status.mission_current = 9;
    run_ticks(node, 100);
    require(output.str().find("航线飞行中，航点进度 10/100\n") != std::string::npos,
            "当前航点应以一基序号和总数显示");

    flight.status.mission_current = 99;
    run_ticks(node, 100);
    require(output.str().find("航线飞行中，航点进度 100/100\n") != std::string::npos,
            "航向最后一个航点时仍应运行并显示 100/100");

    flight.status.mission_current = 100;
    require(node.executeTick() == BT::NodeStatus::SUCCESS, "索引等于总数时航线应完成");
    const auto messages = output.str();
    require(messages.find("节点 Mission 执行成功\n") != std::string::npos &&
                messages.find("101/100") == std::string::npos,
            "航线完成时应直接记录成功");
    require(messages.find("elapsed_ms") == std::string::npos && messages.find("tick_count") == std::string::npos,
            "航线运行和完成日志应省略耗时和 tick 次数");
}

void preflight_rejects_unready_vehicle() {
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Waypoint;
    context.waypoints.resize(1);

    // 未连接
    {
        FakeFlightControl flight;
        flight.status.connected = false;
        BT::NodeConfig node_config;
        node_config.blackboard = BT::Blackboard::create();
        plane::task::MissionNode node("Mission", node_config, &flight, nullptr, &config, &context);
        require(node.executeTick() == BT::NodeStatus::FAILURE && flight.waypoint_calls == 0,
                "飞控未连接时应前置拦截，不得下发单航点");
        std::string detail;
        require(node_config.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                    detail.find("飞控未连接") != std::string::npos,
                "未连接失败详情缺失");
    }
    // 未解锁
    {
        FakeFlightControl flight;
        flight.status.armed = false;
        flight.status.flight_mode = "Posctl";
        BT::NodeConfig node_config;
        node_config.blackboard = BT::Blackboard::create();
        plane::task::MissionNode node("Mission", node_config, &flight, nullptr, &config, &context);
        require(node.executeTick() == BT::NodeStatus::FAILURE && flight.waypoint_calls == 0,
                "飞机未解锁时应前置拦截");
        std::string detail;
        require(node_config.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                    detail.find("飞机未解锁") != std::string::npos &&
                    detail.find("flight_mode=Posctl") != std::string::npos,
                "未解锁失败详情不完整");
    }
    // 未起飞/在地面
    {
        FakeFlightControl flight;
        flight.status.in_air = false;
        flight.status.on_ground = true;
        flight.status.flight_mode = "Hold";
        BT::NodeConfig node_config;
        node_config.blackboard = BT::Blackboard::create();
        plane::task::MissionNode node("Mission", node_config, &flight, nullptr, &config, &context);
        require(node.executeTick() == BT::NodeStatus::FAILURE && flight.waypoint_calls == 0,
                "飞机未起飞时应前置拦截");
        std::string detail;
        require(node_config.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                    detail.find("飞机未起飞") != std::string::npos &&
                    detail.find("in_air=false") != std::string::npos,
                "未起飞失败详情不完整");
    }
}

void start_timeout_detects_mission_mode_rejection(std::ostringstream& output) {
    output.str({});
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 2;
    config.bt_mission_start_timeout_ms = 3000;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Waypoint;
    context.waypoints.resize(1);
    FakeFlightControl flight;
    flight.status.flight_mode = "Hold";
    flight.status.mission_total = 1;
    flight.status.mission_current = 0;
    flight.status.mission_progress_received = true;
    BT::NodeConfig node_config;
    node_config.blackboard = BT::Blackboard::create();
    plane::task::MissionNode node("Mission", node_config, &flight, nullptr, &config, &context);

    // 复现 1 号机场景：StartMission 返回成功，但飞控回报 Critical STATUSTEXT 且未切入 Mission 模式。
    require(node.executeTick() == BT::NodeStatus::RUNNING, "下发后进入启动确认窗口");
    flight.status.last_alert_status_text_type = "Critical";
    flight.status.last_alert_status_text = "Switching to Mission is currently not available";
    flight.status.last_alert_status_text_ms = 1014;

    test_now_ms = 4000;
    // 在 3000 ms 边界内运行 9 个 tick（含第 10 tick 触发进度日志），不得误报「单航点飞行中」。
    run_ticks(node, 9);
    require(output.str().find("单航点飞行中") == std::string::npos,
            "未进入 Mission 模式前不得误报单航点飞行中");
    require(output.str().find("等待进入 Mission 模式，flight_mode=Hold") != std::string::npos,
            "未进入 Mission 模式时进度日志应提示当前 flight_mode");

    test_now_ms = 4001;
    require(node.executeTick() == BT::NodeStatus::FAILURE, "超过 mission_start_timeout_ms 未进入 Mission 应失败");
    std::string detail;
    require(node_config.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                detail.find("单航点启动异常") != std::string::npos &&
                detail.find("3000 毫秒") != std::string::npos &&
                detail.find("flight_mode=Hold") != std::string::npos &&
                detail.find("type=Critical text=Switching to Mission is currently not available") != std::string::npos,
            "启动超时失败详情应包含超时阈值、实际 flight_mode 及飞控 STATUSTEXT 原文");
}

void fast_completion_before_mission_heartbeat_succeeds() {
    test_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Waypoint;
    context.waypoints.resize(1);
    FakeFlightControl flight;
    flight.status.flight_mode = "Hold";
    flight.status.mission_total = 1;
    flight.status.mission_current = 0;
    plane::task::MissionNode node("Mission", BT::NodeConfig{}, &flight, nullptr, &config, &context);

    require(node.executeTick() == BT::NodeStatus::RUNNING, "等待进入 Mission 或完成");
    test_now_ms += 400;
    flight.status.mission_progress_received = true;
    flight.status.mission_current = 1;
    require(node.executeTick() == BT::NodeStatus::SUCCESS, "在 1 Hz 心跳到达前已完成单航点应直接成功");
}

void unexpected_mode_exit_and_runtime_anomalies() {
    plane::core::AppConfig config;
    config.bt_update_rate_hz = 20;
    plane::task::CommandContext context;
    context.type = plane::common::CommandType::Route;
    context.waypoints.resize(3);

    // 1. 进入 Mission 后切入 ReturnToLaunch 立即失败
    {
        test_now_ms = 1000;
        FakeFlightControl flight;
        flight.status.flight_mode = "Hold";
        flight.status.mission_total = 3;
        BT::NodeConfig node_config;
        node_config.blackboard = BT::Blackboard::create();
        plane::task::MissionNode node("Mission", node_config, &flight, nullptr, &config, &context);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "等待进入 Mission");
        test_now_ms += 500;
        flight.status.flight_mode = "Mission";
        require(node.executeTick() == BT::NodeStatus::RUNNING, "进入 Mission 模式后正常运行");

        test_now_ms += 5000;
        flight.status.flight_mode = "ReturnToLaunch";
        flight.status.last_alert_status_text_type = "Critical";
        flight.status.last_alert_status_text = "Failsafe enabled: no datalink";
        flight.status.last_alert_status_text_ms = test_now_ms;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "执行中切入 ReturnToLaunch 应立即失败");
        std::string detail;
        require(node_config.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                    detail.find("异常退出 Mission 模式") != std::string::npos &&
                    detail.find("flight_mode=ReturnToLaunch") != std::string::npos &&
                    detail.find("Failsafe enabled: no datalink") != std::string::npos,
                "异常退模式详情不完整");
    }

    // 2. 进入 Mission 后切入 Hold：1500 ms 内完成仍成功，超过 1500 ms 未完成失败
    {
        test_now_ms = 1000;
        FakeFlightControl flight;
        flight.status.mission_total = 3;
        plane::task::MissionNode node("Mission", BT::NodeConfig{}, &flight, nullptr, &config, &context);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Mission 正常启动");
        test_now_ms += 1000;
        flight.status.flight_mode = "Hold";
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Hold 1500ms 核对宽限内不误报");
        test_now_ms += 900;
        flight.status.mission_current = 3;
        require(node.executeTick() == BT::NodeStatus::SUCCESS, "Hold 宽限期内收到完成进度应成功");
    }
    {
        test_now_ms = 1000;
        FakeFlightControl flight;
        flight.status.mission_total = 3;
        BT::NodeConfig node_config;
        node_config.blackboard = BT::Blackboard::create();
        plane::task::MissionNode node("Mission", node_config, &flight, nullptr, &config, &context);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Mission 正常启动");
        test_now_ms += 1000;
        flight.status.flight_mode = "Hold";
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Hold 首次观测进入宽限");
        test_now_ms += 1500;
        require(node.executeTick() == BT::NodeStatus::RUNNING, "恰好 1500ms 时仍宽限");
        test_now_ms += 1;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "超过 1500ms 仍停留在 Hold 未完成应失败");
        std::string detail;
        require(node_config.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                    detail.find("flight_mode=Hold") != std::string::npos,
                "Hold 退出失败详情不完整");
    }

    // 3. 飞控断连 / 重连、上锁、离地丢失、航点总数异常变化
    {
        test_now_ms = 1000;
        FakeFlightControl flight;
        flight.status.mission_total = 3;
        BT::NodeConfig node_config;
        node_config.blackboard = BT::Blackboard::create();
        plane::task::MissionNode node("Mission", node_config, &flight, nullptr, &config, &context);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "启动");
        flight.status.link_generation = 2;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "飞控重连代次变化应失败");
    }
    {
        test_now_ms = 1000;
        FakeFlightControl flight;
        flight.status.mission_total = 3;
        plane::task::MissionNode node("Mission", BT::NodeConfig{}, &flight, nullptr, &config, &context);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "启动");
        flight.status.armed = false;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "执行中上锁应失败");
    }
    {
        test_now_ms = 1000;
        FakeFlightControl flight;
        flight.status.mission_total = 3;
        plane::task::MissionNode node("Mission", BT::NodeConfig{}, &flight, nullptr, &config, &context);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "启动");
        flight.status.in_air = false;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "执行中离地状态丢失应失败");
    }
    {
        test_now_ms = 1000;
        FakeFlightControl flight;
        flight.status.mission_total = 3;
        plane::task::MissionNode node("Mission", BT::NodeConfig{}, &flight, nullptr, &config, &context);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "启动");
        flight.status.mission_progress_received = true;
        flight.status.mission_total = 0;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "执行中航点总数异常变为 0 应失败");
    }
}

}  // namespace

// 测试目标替换时间源，验证长时间运行而无需真实等待或连接飞控。
namespace plane::core {
std::int64_t now_ms() { return test_now_ms; }
}  // namespace plane::core

int main() {
    std::ostringstream output;
    const auto previous_logger = spdlog::default_logger();
    auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(output);
    auto logger = std::make_shared<spdlog::logger>("mission_node_timeout", sink);
    logger->set_pattern("%v");
    logger->set_level(spdlog::level::info);
    spdlog::set_default_logger(logger);
    try {
        route_waits_until_finished();
        waypoint_keeps_timeout();
        route_can_be_halted(output);
        route_dispatch_failure_is_preserved();
        route_logs_received_waypoint_progress(output);
        preflight_rejects_unready_vehicle();
        start_timeout_detects_mission_mode_rejection(output);
        fast_completion_before_mission_heartbeat_succeeds();
        unexpected_mode_exit_and_runtime_anomalies();
    } catch (const std::exception& error) {
        spdlog::set_default_logger(previous_logger);
        SPDLOG_ERROR("航线超时与异常识别回归测试失败: {}", error.what());
        return 1;
    }
    spdlog::set_default_logger(previous_logger);
    SPDLOG_INFO("航线超时与异常识别回归测试通过");
    return 0;
}

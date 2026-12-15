#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/config.h"
#include "core/system_param_api.h"
#include "core/time_utils.h"
#include "flight_control/flight_control_api.h"
#include "state/state_store_api.h"
#include "task/command_context.h"
#include "task/nodes/arm_node.h"
#include "task/nodes/disarm_node.h"
#include "task/nodes/land_node.h"
#include "task/nodes/mission_node.h"
#include "task/nodes/rtl_node.h"
#include "task/nodes/takeoff_node.h"

namespace {

std::int64_t g_now_ms = 1000;

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

plane::flight_control::FlightStatus make_status(bool connected, bool armed, bool in_air, bool on_ground,
                                                bool landed_in_air, std::string mode, std::uint64_t link_gen) {
    plane::flight_control::FlightStatus s;
    s.connected = connected;
    s.armed = armed;
    s.in_air = in_air;
    s.on_ground = on_ground;
    s.landed_in_air = landed_in_air;
    s.flight_mode = std::move(mode);
    s.link_generation = link_gen;
    return s;
}

class FakeFlightControl final : public plane::flight_control::FlightControlApi {
   public:
    plane::flight_control::FlightStatus status = make_status(true, false, false, true, false, "Hold", 1);
    bool arm_ok = true;
    bool can_advance = true;
    bool pause_control_on_arm = false;
    bool disarm_ok = true;
    bool takeoff_ok = true;
    bool land_ok = true;
    bool rtl_ok = true;
    bool route_ok = true;
    bool goto_ok = true;
    int arm_calls = 0;
    int disarm_calls = 0;
    int takeoff_calls = 0;
    int land_calls = 0;
    int rtl_calls = 0;
    int route_calls = 0;
    int goto_calls = 0;

    bool control_can_advance() const override { return can_advance; }

    bool arm(std::string& error) override {
        ++arm_calls;
        if (pause_control_on_arm) {
            can_advance = false;
        }
        if (!arm_ok) {
            error = "模拟解锁失败";
        }
        return arm_ok;
    }
    bool disarm(std::string& error) override {
        ++disarm_calls;
        if (!disarm_ok) {
            error = "模拟上锁失败";
        }
        return disarm_ok;
    }
    bool takeoff(float, std::string& error) override {
        ++takeoff_calls;
        if (!takeoff_ok) {
            error = "模拟起飞失败";
        }
        return takeoff_ok;
    }
    bool land(std::string& error) override {
        ++land_calls;
        if (!land_ok) {
            error = "模拟降落失败";
        }
        return land_ok;
    }
    bool return_to_launch(std::string& error) override {
        ++rtl_calls;
        if (!rtl_ok) {
            error = "模拟返航失败";
        }
        return rtl_ok;
    }
    bool hold(std::string&) override { return true; }
    bool stop_motor(std::string&) override { return true; }
    bool goto_waypoint(const plane::common::GeoPoint&, std::string& error) override {
        ++goto_calls;
        if (!goto_ok) {
            error = "模拟航点失败";
        }
        return goto_ok;
    }
    bool execute_route(const std::vector<plane::common::GeoPoint>&, std::string& error) override {
        ++route_calls;
        if (!route_ok) {
            error = "模拟航线失败";
        }
        return route_ok;
    }
    bool set_ned_velocity(const plane::common::NedVelocity&, std::string&) override { return true; }
    bool set_ned_velocity_acceleration(const plane::common::VelocityCommand&, double, std::string&) override {
        return true;
    }
    bool set_attitude(const plane::flight_control::AttitudeSetpoint&, std::string&) override { return true; }
    bool get_cached_flight_control_params(plane::flight_control::FlightControlParams&, std::string&) const override {
        return true;
    }
    std::optional<plane::flight_control::TerminalGuidanceStatus> terminal_guidance_status() const override {
        return std::nullopt;
    }
    bool start_terminal_guidance(std::uint64_t, std::string&) override { return true; }
    void clear_offboard() override {}
    std::string link_state() const override { return status.connected ? "connected" : "disconnected"; }
    plane::flight_control::FlightStatus flight_status() const override { return status; }
};

class FakeStateStore final : public plane::state::StateStoreApi {
   public:
    plane::common::VehicleState state;

    plane::common::VehicleState own_state() const override { return state; }
    std::vector<plane::common::VehicleState> peer_states() const override { return {}; }
    bool peer_state(const std::string&, plane::common::VehicleState&) const override { return false; }
    plane::state::GcsLinkState gcs_link() const override { return {}; }
    void update_own_state(const plane::common::VehicleState&) override {}
    void update_peer_state(const plane::common::VehicleState&) override {}
    void set_gcs_link_connected(bool) override {}
};

class FakeSystemParam final : public plane::core::SystemParamApi {
   public:
    plane::common::SystemParam value{10.0};
    plane::common::SystemParam current() const override { return value; }
};

BT::NodeConfig make_config() {
    BT::NodeConfig config;
    config.blackboard = BT::Blackboard::create();
    return config;
}

void test_arm_disconnect_reconnect_and_spinup_reset() {
    g_now_ms = 1000;
    plane::core::AppConfig config;
    config.bt_node_timeout_ms = 10000;
    FakeFlightControl flight;
    FakeStateStore states;
    auto bt_config = make_config();
    plane::task::ArmNode node("Arm", bt_config, &flight, &states, &config);

    require(node.executeTick() == BT::NodeStatus::RUNNING && flight.arm_calls == 1, "Arm 首次 tick 应下发并运行");
    flight.status.armed = true;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "Arm 刚解锁需等待起转稳定窗口");

    // 断链期间即使 armed 保持或清零，都不得误判成功，且应复位 armed_at_ms_。
    g_now_ms += 600;
    flight.status.connected = false;
    flight.status.armed = false;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "Arm 断链期间应保持 RUNNING（方案 A）");

    // 同一代次恢复连接后重新起转计时，500ms 不足 1000ms 窗口。
    flight.status.connected = true;
    flight.status.armed = true;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "断链恢复后应重新开始起转计时");
    g_now_ms += 500;
    require(node.executeTick() == BT::NodeStatus::RUNNING, "未满 1000ms 起转窗口不得完成");
    g_now_ms += 600;
    require(node.executeTick() == BT::NodeStatus::SUCCESS, "稳定解锁满 1000ms 后应返回 SUCCESS");

    // 连接代次变化（确认断链重连）应返回 FAILURE。
    g_now_ms = 1000;
    flight.status = make_status(true, false, false, true, false, "Hold", 2);
    auto bt_config2 = make_config();
    plane::task::ArmNode node2("Arm", bt_config2, &flight, &states, &config);
    require(node2.executeTick() == BT::NodeStatus::RUNNING, "Arm 第二次应下发");
    flight.status.link_generation = 3;
    flight.status.armed = true;
    require(node2.executeTick() == BT::NodeStatus::FAILURE, "Arm 期间连接代次变化应判败");
}

void test_disarm_land_rtl_takeoff_option_a() {
    plane::core::AppConfig config;
    config.bt_node_timeout_ms = 10000;
    FakeStateStore states;
    FakeSystemParam params;

    // Disarm: 断链清零 armed 不得误判 SUCCESS；重连代次变化判败。
    {
        g_now_ms = 1000;
        FakeFlightControl flight;
        flight.status = make_status(true, true, false, true, false, "Hold", 5);
        auto bt_config = make_config();
        plane::task::DisarmNode node("Disarm", bt_config, &flight, &states, &config);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Disarm 应进入运行");
        flight.status.connected = false;
        flight.status.armed = false;
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Disarm 断链期间不得将清零后的 armed=false 误判为成功");
        flight.status.connected = true;
        flight.status.link_generation = 6;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "Disarm 重连后代次变化应判败");
    }

    // Land: 断链期间即使 on_ground=true && armed=false 也不得误判 SUCCESS；重连判败。
    {
        g_now_ms = 1000;
        FakeFlightControl flight;
        flight.status = make_status(true, true, true, false, true, "Hold", 10);
        auto bt_config = make_config();
        plane::task::LandNode node("Land", bt_config, &flight, &states, &config);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Land 应进入运行");
        flight.status.connected = false;
        flight.status.armed = false;
        flight.status.in_air = false;
        flight.status.on_ground = true;
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Land 断链期间不得误判已着陆");
        flight.status.connected = true;
        flight.status.link_generation = 11;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "Land 重连代次变化应判败");
    }

    // RTL: 同上。
    {
        g_now_ms = 1000;
        FakeFlightControl flight;
        flight.status = make_status(true, true, true, false, true, "Hold", 20);
        auto bt_config = make_config();
        plane::task::RtlNode node("RTL", bt_config, &flight, &states, &config);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "RTL 应进入运行");
        flight.status.connected = false;
        flight.status.armed = false;
        flight.status.in_air = false;
        flight.status.on_ground = true;
        require(node.executeTick() == BT::NodeStatus::RUNNING, "RTL 断链期间不得误判已返航着陆");
        flight.status.connected = true;
        flight.status.link_generation = 21;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "RTL 重连代次变化应判败");
    }

    // Takeoff: 非有限起飞高度应立即失败；正常下发后断链保持 RUNNING、重连判败。
    {
        g_now_ms = 1000;
        plane::task::CommandContext bad_ctx;
        bad_ctx.takeoffHeight_m = std::numeric_limits<float>::quiet_NaN();
        FakeFlightControl flight;
        auto bt_config = make_config();
        plane::task::TakeoffNode node("Takeoff", bt_config, &flight, &states, &config, &params, &bad_ctx);
        require(node.executeTick() == BT::NodeStatus::FAILURE && flight.takeoff_calls == 0,
                "非有限起飞高度应被拒绝且不得调用飞控 takeoff");
    }
    {
        g_now_ms = 1000;
        plane::task::CommandContext ctx;
        ctx.takeoffHeight_m = 20.0F;
        FakeFlightControl flight;
        flight.status = make_status(true, true, false, true, false, "Hold", 30);
        auto bt_config = make_config();
        plane::task::TakeoffNode node("Takeoff", bt_config, &flight, &states, &config, &params, &ctx);
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Takeoff 应进入运行");
        flight.status.flight_mode = "Takeoff";
        flight.status.in_air = true;
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Takeoff 中保持 RUNNING");
        flight.status.connected = false;
        flight.status.flight_mode = "Hold";
        flight.status.landed_in_air = true;
        require(node.executeTick() == BT::NodeStatus::RUNNING, "Takeoff 断链期间不得误判成功");
        flight.status.connected = true;
        flight.status.link_generation = 31;
        require(node.executeTick() == BT::NodeStatus::FAILURE, "Takeoff 重连代次变化应判败");
    }
}

void test_mission_node_multi_waypoint_type_completes() {
    plane::core::AppConfig config;
    FakeStateStore states;

    // 1) CommandType::Waypoint 即使携带多个航点，也只下发首个航点（goto_waypoint）且期望总数为 1。
    {
        g_now_ms = 1000;
        plane::task::CommandContext ctx;
        ctx.type = plane::common::CommandType::Waypoint;
        ctx.waypoints = {
            {30.001, 120.001, 120.0F, 20.0F},
            {30.002, 120.002, 120.0F, 20.0F},
            {30.003, 120.003, 120.0F, 20.0F},
        };
        FakeFlightControl flight;
        flight.status = make_status(true, true, true, false, true, "Hold", 1);
        auto bt_config = make_config();
        plane::task::MissionNode node("Waypoint", bt_config, &flight, &states, &config, &ctx);

        require(node.executeTick() == BT::NodeStatus::RUNNING && flight.goto_calls == 1 && flight.route_calls == 0,
                "Waypoint 指令应调用 goto_waypoint");
        flight.status.flight_mode = "Mission";
        flight.status.mission_progress_received = true;
        flight.status.mission_total = 1;
        flight.status.mission_current = 0;
        require(node.executeTick() == BT::NodeStatus::RUNNING, "单航点进行中不得因多航点列表误判总数异常");

        flight.status.mission_current = 1;
        flight.status.flight_mode = "Hold";
        require(node.executeTick() == BT::NodeStatus::SUCCESS, "单航点完成（1/1）应返回 SUCCESS");
    }

    // 2) CommandType::Route 携带 3 个航点，调用 execute_route 并等待全部 3 航点完成。
    {
        g_now_ms = 1000;
        plane::task::CommandContext ctx;
        ctx.type = plane::common::CommandType::Route;
        ctx.waypoints = {
            {30.001, 120.001, 120.0F, 20.0F},
            {30.002, 120.002, 120.0F, 20.0F},
            {30.003, 120.003, 120.0F, 20.0F},
        };
        FakeFlightControl flight;
        flight.status = make_status(true, true, true, false, true, "Hold", 1);
        auto bt_config = make_config();
        plane::task::MissionNode node("Route", bt_config, &flight, &states, &config, &ctx);

        require(node.executeTick() == BT::NodeStatus::RUNNING && flight.route_calls == 1,
                "Route 应调用 execute_route");
        flight.status.flight_mode = "Mission";
        flight.status.mission_progress_received = true;
        flight.status.mission_total = 3;
        flight.status.mission_current = 1;
        require(node.executeTick() == BT::NodeStatus::RUNNING, "仅到第 1 航点不应提前完成");

        flight.status.mission_current = 3;
        flight.status.flight_mode = "Hold";
        require(node.executeTick() == BT::NodeStatus::SUCCESS, "完成全部 3 个航点并切回 Hold 应返回 SUCCESS");
    }
}

void test_dispatch_failure_not_silently_retried() {
    g_now_ms = 1000;
    plane::core::AppConfig config;
    FakeFlightControl flight;
    flight.arm_ok = false;
    flight.pause_control_on_arm = true;
    FakeStateStore states;
    auto bt_config = make_config();
    plane::task::ArmNode node("Arm", bt_config, &flight, &states, &config);

    // 首次派发失败且恰逢 CheckingHold 核对窗口暂停控制权：暂保持 RUNNING，锁存 pending_dispatch_failure_。
    require(node.executeTick() == BT::NodeStatus::RUNNING && flight.arm_calls == 1,
            "派发失败遇控制门控暂停时应暂保持 RUNNING");
    // 控制门控未恢复前继续保持 RUNNING，不得重试派发。
    require(node.executeTick() == BT::NodeStatus::RUNNING && flight.arm_calls == 1,
            "控制门控暂停期间不得重复派发");
    // 控制权恢复后立即按锁存失败返回 FAILURE，不得静默重发 arm()。
    flight.can_advance = true;
    require(node.executeTick() == BT::NodeStatus::FAILURE && flight.arm_calls == 1,
            "控制权恢复后必须按 pending_dispatch_failure_ 判败而非静默重试");
}

}  // namespace

namespace plane::core {
std::int64_t now_ms() { return g_now_ms; }
}  // namespace plane::core

int main() {
    test_arm_disconnect_reconnect_and_spinup_reset();
    test_disarm_land_rtl_takeoff_option_a();
    test_mission_node_multi_waypoint_type_completes();
    test_dispatch_failure_not_silently_retried();
    return 0;
}

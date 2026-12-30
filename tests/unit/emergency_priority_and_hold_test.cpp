#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <iostream>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "camera/camera_control_api.h"
#include "communication/communication_api.h"
#include "communication/communication_events.h"
#include "core/config.h"
#include "core/event_bus.h"
#include "core/system_param_api.h"
#include "flight_control/flight_control_api.h"
#include "state/state_store_api.h"
#include "target/target_store_api.h"
#include "task/nodes/disarm_node.h"
#include "task/nodes/stop_motor_node.h"
#include "task/task_execution_engine.h"
#include "task/task_scheduler.h"

namespace {

using namespace plane;
using Clock = std::chrono::steady_clock;

void require(bool condition, const std::string& detail) {
    if (!condition) {
        throw std::runtime_error(detail);
    }
}

common::GeoPoint make_wp(float height_m, double lat = 30.001, double lon = 120.001) {
    common::GeoPoint pt{};
    pt.latitude = lat;
    pt.longitude = lon;
    pt.height = height_m;
    pt.altitude = height_m + 50.0F;
    return pt;
}

class FakeFlightControl final : public flight_control::FlightControlApi {
   public:
    mutable std::mutex mutex;
    mutable std::condition_variable cv;
    flight_control::FlightStatus status{};
    flight_control::OwnMotionState motion{};
    std::optional<flight_control::TerminalGuidanceStatus> terminal_status;
    bool can_advance = true;

    int hold_calls = 0;
    int hold_on_cleanup_calls = 0;
    int clear_offboard_calls = 0;
    int discard_offboard_calls = 0;
    int stop_terminal_calls = 0;
    int stop_motor_calls = 0;
    int disarm_calls = 0;
    int abort_smooth_brake_calls = 0;
    int takeoff_calls = 0;
    int goto_calls = 0;
    int route_calls = 0;

    FakeFlightControl() {
        status.connected = true;
        status.armed = true;
        status.in_air = true;
        status.on_ground = false;
        status.landed_in_air = true;
        status.flight_mode = "Hold";
        status.link_generation = 1;

        motion.connected = true;
        motion.in_air = true;
        motion.position_valid = true;
        motion.geoPos = make_wp(100.0F, 30.0, 120.0);
        motion.receive_time_s = 10.0;
    }

    void set_mode(const std::string& mode) {
        std::lock_guard<std::mutex> lock(mutex);
        status.flight_mode = mode;
    }

    void set_height(float height_m) {
        std::lock_guard<std::mutex> lock(mutex);
        motion.geoPos.height = height_m;
        motion.geoPos.altitude = height_m + 50.0F;
    }

    void set_in_air(bool in_air) {
        std::lock_guard<std::mutex> lock(mutex);
        status.in_air = in_air;
        status.on_ground = !in_air;
        status.landed_in_air = in_air;
        motion.in_air = in_air;
    }

    bool wait_until(const std::function<bool()>& pred, int timeout_ms = 2000) {
        std::unique_lock<std::mutex> lock(mutex);
        return cv.wait_for(lock, std::chrono::milliseconds(timeout_ms), pred);
    }

    bool control_can_advance() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return can_advance;
    }
    void abort_smooth_brake() override {
        std::lock_guard<std::mutex> lock(mutex);
        ++abort_smooth_brake_calls;
        cv.notify_all();
    }
    bool end_control(std::uint64_t, bool acknowledge_takeover) override {
        std::lock_guard<std::mutex> lock(mutex);
        if (!can_advance && !acknowledge_takeover) {
            return false;
        }
        can_advance = true;
        return true;
    }
    bool arm(std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        status.armed = true;
        return true;
    }
    bool disarm(std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++disarm_calls;
        status.armed = false;
        cv.notify_all();
        return true;
    }
    bool takeoff(float, std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++takeoff_calls;
        status.flight_mode = "Takeoff";
        status.in_air = true;
        status.on_ground = false;
        motion.in_air = true;
        cv.notify_all();
        return true;
    }
    bool land(std::string&) override { return true; }
    bool return_to_launch(std::string&) override { return true; }
    bool hold(std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++hold_calls;
        status.flight_mode = "Hold";
        cv.notify_all();
        return true;
    }
    bool hold_on_cleanup(std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++hold_on_cleanup_calls;
        status.flight_mode = "Hold";
        cv.notify_all();
        return true;
    }
    bool stop_motor(std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++stop_motor_calls;
        status.armed = false;
        cv.notify_all();
        return true;
    }
    bool goto_waypoint(const common::GeoPoint&, std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++goto_calls;
        status.flight_mode = "Mission";
        status.mission_current = 0;
        status.mission_total = 1;
        status.mission_progress_received = true;
        cv.notify_all();
        return true;
    }
    bool execute_route(const std::vector<common::GeoPoint>& pts, std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++route_calls;
        status.flight_mode = "Mission";
        status.mission_current = 0;
        status.mission_total = static_cast<int>(pts.size());
        status.mission_progress_received = true;
        cv.notify_all();
        return true;
    }
    bool set_ned_velocity(const common::NedVelocity&, std::string&) override { return true; }
    bool set_ned_velocity_acceleration(const common::VelocityCommand&, double, std::string&) override { return true; }
    bool set_attitude(const flight_control::AttitudeSetpoint&, std::string&) override { return true; }
    bool get_cached_flight_control_params(flight_control::FlightControlParams&, std::string&) const override {
        return true;
    }
    std::optional<flight_control::TerminalGuidanceStatus> terminal_guidance_status() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return terminal_status;
    }
    bool start_terminal_guidance(std::uint64_t, std::string&) override { return true; }
    bool stop_terminal_guidance(std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++stop_terminal_calls;
        cv.notify_all();
        return true;
    }
    void discard_offboard_state() override {
        std::lock_guard<std::mutex> lock(mutex);
        ++discard_offboard_calls;
        cv.notify_all();
    }
    void clear_offboard() override {
        std::lock_guard<std::mutex> lock(mutex);
        ++clear_offboard_calls;
        cv.notify_all();
    }
    std::string link_state() const override { return "connected"; }
    flight_control::FlightStatus flight_status() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return status;
    }
    common::VehicleState own_state() const override {
        std::lock_guard<std::mutex> lock(mutex);
        common::VehicleState s{};
        s.fcLinkState = status.connected ? "connected" : "disconnected";
        s.flightMode = status.flight_mode;
        s.inair = status.in_air;
        s.geoPos = motion.geoPos;
        return s;
    }
    flight_control::OwnMotionState own_motion_state() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return motion;
    }
};

class FakeStateStore final : public state::StateStoreApi {
   public:
    explicit FakeStateStore(const FakeFlightControl& fc) : fc_(fc) {}
    common::VehicleState own_state() const override { return fc_.own_state(); }
    std::vector<common::VehicleState> peer_states() const override { return {}; }
    bool peer_state(const std::string&, common::VehicleState&) const override { return false; }
    state::GcsLinkState gcs_link() const override { return {}; }
    void update_own_state(const common::VehicleState&) override {}
    void update_peer_state(const common::VehicleState&) override {}
    void set_gcs_link_connected(bool) override {}

   private:
    const FakeFlightControl& fc_;
};

class FakeSystemParam final : public core::SystemParamApi {
   public:
    common::SystemParam value{20.0};
    common::SystemParam current() const override { return value; }
};

class FakeTargetStore final : public target::TargetStoreApi {
   public:
    std::vector<common::GcsTarget> gcs_targets() const override { return {}; }
    bool gcs_target(const std::string&, common::GcsTarget&) const override { return false; }
    std::vector<common::GcsTarget> gcs_target_history(const std::string&) const override { return {}; }
    std::optional<std::int64_t> gcs_target_last_received_ms(const std::string&) const override { return std::nullopt; }
    std::uint64_t gcs_target_revision() const override { return 0; }
    target::GcsTargetUpdates gcs_target_updates_after(const std::string&, std::uint64_t) const override { return {}; }
    std::uint64_t prepare_task_targets(const std::string&, const std::vector<common::GcsTarget>&,
                                       std::optional<std::uint64_t>) override {
        return 0;
    }
    void set_required_gcs_target(std::optional<std::string>) override {}
    void lock_required_gcs_target(const std::string&) override {}
};

class FakeCameraControl final : public camera::CameraControlApi {
   public:
    void submit_command(const common::PodCommand&, std::chrono::steady_clock::time_point) override {}
    std::optional<common::PodState> pod_state() const override { return std::nullopt; }
    std::optional<camera::PodGimbalState> gimbal_state() const override { return std::nullopt; }
    camera::PodOpticalState optical_state() const override { return {}; }
    void begin_task_gimbal_control() override {}
    void end_task_gimbal_control() override {}
    bool set_task_gimbal_angles(std::optional<camera::TaskGimbalAngles>) override { return true; }
    bool tracking_valid() const override { return false; }
    void set_task_auto_lock_enabled(bool) override {}
};

class FakeCommunication final : public communication::CommunicationApi {
   public:
    bool sendToStation(const communication::OutgoingMessage&) override { return true; }
    bool sendToPlane(const std::string&, const communication::OutgoingMessage&) override { return true; }
    bool sendToAll(const communication::OutgoingMessage&) override { return true; }
    bool queryAgent(const std::string&, common::Message&, std::string&, int) override { return false; }
};

void test_emergency_nodes_bypass_control_gate() {
    core::AppConfig config;
    FakeFlightControl fc;
    fc.can_advance = false;  // 模拟 CheckingHold 或 Takeover 门控关闭
    FakeStateStore states(fc);
    BT::NodeConfig bt_cfg;
    bt_cfg.blackboard = BT::Blackboard::create();

    task::StopMotorNode stop_node("StopMotor", bt_cfg, &fc, &states, &config);
    require(stop_node.executeTick() == BT::NodeStatus::SUCCESS && fc.stop_motor_calls == 1,
            "StopMotorNode 在门控关闭时仍必须立即穿透下发停桨");

    fc.status.armed = true;
    task::DisarmNode disarm_node("Disarm", bt_cfg, &fc, &states, &config);
    require(disarm_node.executeTick() == BT::NodeStatus::SUCCESS && fc.disarm_calls == 1,
            "DisarmNode 在门控关闭时仍必须立即穿透下发上锁");
}

void test_emergency_preempts_px4_terminal_without_4s_wait() {
    core::AppConfig config;
    config.bt_update_rate_hz = 50;
    config.midcourse_target_timeout_ms = 60000;
    config.px4_terminal_stop_timeout_ms = 4000;
    config.anti_uav_guidance_mode = core::AntiUavGuidanceMode::MidcoursePx4Terminal;

    core::EventBus bus;
    FakeFlightControl fc;
    FakeStateStore states(fc);
    FakeSystemParam sys_param;
    FakeTargetStore target_store;
    FakeCameraControl camera;
    FakeCommunication comm;

    task::TaskExecutionEngine engine(bus, config, fc, states, sys_param, target_store, camera);
    task::TaskScheduler scheduler(bus, config, &engine);
    scheduler.set_communication(comm);
    require(engine.start() && scheduler.start(), "引擎与调度器启动失败");

    auto send_task = [&](const std::string& id, common::TaskAction action, bool wait_idle = true) {
        common::TaskInfo t{id, common::TaskCode::AntiUav, "target-1", action};
        bus.publish(communication::events::kTaskInfoReceived,
                    communication::ReceivedControl<common::TaskInfo>{t, Clock::now()});
        if (wait_idle) {
            require(scheduler.wait_idle_for(std::chrono::seconds(2)), "调度器等待任务派发空闲超时: " + id);
        }
    };
    auto send_cmd = [&](const std::string& id, common::CommandType type, bool wait_idle = true) {
        common::Command c;
        c.commandId = id;
        c.type = type;
        bus.publish(communication::events::kCommandReceived,
                    communication::ReceivedControl<common::Command>{c, Clock::now()});
        if (wait_idle) {
            require(scheduler.wait_idle_for(std::chrono::seconds(2)), "调度器等待指令派发空闲超时: " + id);
        }
    };

    // 1) 直接在 midcourse_px4_terminal Striking 态下发 StopMotor：绝不能阻塞 4000 ms
    fc.set_mode("Offboard");
    {
        std::lock_guard<std::mutex> lock(fc.mutex);
        flight_control::TerminalGuidanceStatus tg{};
        tg.ready = true;
        tg.state = flight_control::TerminalGuidanceState::Striking;
        tg.link_generation = 1;
        tg.received_at = Clock::now();
        fc.terminal_status = tg;
    }
    send_task("px4-strike-1", common::TaskAction::Start);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    const auto t0 = Clock::now();
    send_cmd("emerg-kill-1", common::CommandType::StopMotor);
    require(fc.wait_until([&]() { return fc.stop_motor_calls == 1; }, 500), "StopMotor 未在 500 ms 内下发");
    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    require(elapsed_ms < 400, "StopMotor 被 midcourse_px4_terminal 阻塞: elapsed_ms=" + std::to_string(elapsed_ms));
    {
        std::lock_guard<std::mutex> lock(fc.mutex);
        require(fc.stop_terminal_calls == 1, "紧急抢占仅应尽力发送 1 次非阻塞 TUNNEL Stop");
        require(fc.discard_offboard_calls == 1, "紧急抢占应直接 discard_offboard_state");
        require(fc.clear_offboard_calls == 0 && fc.hold_calls == 0 && fc.hold_on_cleanup_calls == 0,
                "紧急抢占严禁进入缓减速或发 Hold");
    }

    // 2) 并发场景：TaskInfo(Stop) 已进入 4000 ms PX4 Stop 等待，此时并发发 Disarm 必须立即唤醒打断并上锁
    send_task("px4-strike-2", common::TaskAction::Start);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    send_task("px4-strike-2", common::TaskAction::Stop, false);
    require(fc.wait_until([&]() { return fc.stop_terminal_calls >= 2; }, 500), "TaskInfo(Stop) 未进入末制导 Stop 等待");
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    const auto t1 = Clock::now();
    send_cmd("emerg-disarm-2", common::CommandType::Disarm);
    require(fc.wait_until([&]() { return fc.disarm_calls == 1; }, 500), "Disarm 未能及时打断在途 Stop 等待并下发");
    const auto elapsed2_ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t1).count();
    require(elapsed2_ms < 400,
            "Disarm 未立即打断 4000 ms PX4 Stop 等待: elapsed_ms=" + std::to_string(elapsed2_ms));

    scheduler.stop();
    engine.stop();
}

void test_non_offboard_hold_on_replace_stop_and_geofence() {
    core::AppConfig config;
    config.bt_update_rate_hz = 50;
    config.bt_mission_start_timeout_ms = 3000;
    config.bt_height_adjust_tolerance_m = 1.0;
    config.midcourse_target_timeout_ms = 60000;
    config.geofence_enabled = true;
    config.geofence_max_height_m = 250.0;

    core::EventBus bus;
    FakeFlightControl fc;
    FakeStateStore states(fc);
    FakeSystemParam sys_param;
    FakeTargetStore target_store;
    FakeCameraControl camera;
    FakeCommunication comm;

    task::TaskExecutionEngine engine(bus, config, fc, states, sys_param, target_store, camera);
    task::TaskScheduler scheduler(bus, config, &engine);
    scheduler.set_communication(comm);
    require(engine.start() && scheduler.start(), "引擎与调度器启动失败");

    auto send_task = [&](const std::string& id, common::TaskAction action) {
        common::TaskInfo t{id, common::TaskCode::AntiUav, "target-1", action};
        bus.publish(communication::events::kTaskInfoReceived,
                    communication::ReceivedControl<common::TaskInfo>{t, Clock::now()});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "调度器等待任务派发空闲超时: " + id);
    };
    auto send_cmd = [&](const std::string& id, common::CommandType type, std::vector<common::GeoPoint> wps = {}) {
        common::Command c;
        c.commandId = id;
        c.type = type;
        c.waypoints = std::move(wps);
        bus.publish(communication::events::kCommandReceived,
                    communication::ReceivedControl<common::Command>{c, Clock::now()});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "调度器等待指令派发空闲超时: " + id);
    };

    // 1) Waypoint(Mission 阶段) 被 AntiUav 替换 -> 主动调用 hold_on_cleanup 切 Hold
    fc.set_in_air(true);
    fc.set_height(100.0F);
    fc.set_mode("Hold");
    send_cmd("wp-1", common::CommandType::Waypoint, {make_wp(100.0F)});
    require(fc.wait_until([&]() { return fc.goto_calls == 1; }), "Waypoint 未进入 Mission");
    send_task("antiuav-replace-wp", common::TaskAction::Start);
    {
        std::lock_guard<std::mutex> lock(fc.mutex);
        require(fc.hold_on_cleanup_calls == 1 && fc.status.flight_mode == "Hold",
                "Waypoint(Mission) 被 AntiUav 替换时必须主动切 Hold");
    }

    // 2) Route(AdjustHeight 阶段) 被 AntiUav 替换 -> 主动切 Hold；再被 StopMotor 抢占 -> 不切 Hold
    fc.set_height(80.0F);
    send_cmd("route-adj-1", common::CommandType::Route, {make_wp(120.0F)});
    require(fc.wait_until([&]() { return fc.goto_calls == 2; }), "Route 未进入 AdjustHeight 临时航点");
    send_task("antiuav-replace-adj", common::TaskAction::Start);
    {
        std::lock_guard<std::mutex> lock(fc.mutex);
        require(fc.hold_on_cleanup_calls == 2 && fc.status.flight_mode == "Hold",
                "Route(AdjustHeight) 被 AntiUav 替换时必须主动切 Hold");
    }

    fc.set_height(80.0F);
    send_cmd("route-adj-kill", common::CommandType::Route, {make_wp(120.0F)});
    require(fc.wait_until([&]() { return fc.goto_calls == 3; }), "Route(AdjustHeight) 未启动");
    send_cmd("kill-adj", common::CommandType::StopMotor);
    require(fc.wait_until([&]() { return fc.stop_motor_calls == 1; }), "StopMotor 未抢占 AdjustHeight");
    {
        std::lock_guard<std::mutex> lock(fc.mutex);
        require(fc.hold_on_cleanup_calls == 2 && fc.hold_calls == 0,
                "AdjustHeight 被 StopMotor 抢占时严禁切 Hold");
    }

    // 3) Route(AdjustHeight 阶段) 触发地理围栏超限 -> 统一由 cleanup_control_for 切 1 次 Hold
    fc.set_height(100.0F);
    fc.status.armed = true;
    send_cmd("route-adj-geofence", common::CommandType::Route, {make_wp(140.0F)});
    require(fc.wait_until([&]() { return fc.goto_calls == 4; }), "Route(AdjustHeight) 未启动");
    fc.set_height(260.0F);
    require(fc.wait_until([&]() { return fc.hold_on_cleanup_calls == 3; }),
            "AdjustHeight 地理围栏超限必须由引擎清理切 Hold");

    // 4) AntiUav 处于 Takeoff 爬升阶段收到 TaskInfo(Stop) -> 主动切 Hold
    fc.set_height(10.0F);
    fc.set_in_air(false);
    fc.set_mode("Hold");
    send_task("antiuav-takeoff-stop", common::TaskAction::Start);
    require(fc.wait_until([&]() { return fc.takeoff_calls == 1; }), "AntiUav 未进入 Takeoff 阶段");
    send_task("antiuav-takeoff-stop", common::TaskAction::Stop);
    {
        std::lock_guard<std::mutex> lock(fc.mutex);
        require(fc.hold_on_cleanup_calls == 4 && fc.status.flight_mode == "Hold",
                "AntiUav 在 Takeoff 阶段收到 TaskInfo(Stop) 必须主动切 Hold");
    }

    // 5) Waypoint(Mission 阶段) 被独立 Hover 替换 -> 清理期不重复发 hold_on_cleanup，仅由 HoverNode 发 1 次 hold
    fc.set_in_air(true);
    fc.set_height(100.0F);
    send_cmd("wp-before-hover", common::CommandType::Waypoint, {make_wp(100.0F)});
    require(fc.wait_until([&]() { return fc.goto_calls == 5; }), "Waypoint 未进入 Mission");
    send_cmd("hover-replace-wp", common::CommandType::Hover);
    require(fc.wait_until([&]() { return fc.hold_calls == 1; }), "HoverNode 未下发 Hold");
    {
        std::lock_guard<std::mutex> lock(fc.mutex);
        require(fc.hold_on_cleanup_calls == 4, "Mission 被 Hover 替换时清理期不应重复调 hold_on_cleanup");
    }

    // 6) Waypoint(Mission 阶段) 收到遥控器 CH7 平滑接管事件 -> 非 Offboard 空中模式直接切 Hold（严守红线 #12）
    fc.set_in_air(true);
    fc.set_height(100.0F);
    send_cmd("wp-rc-takeover", common::CommandType::Waypoint, {make_wp(100.0F)});
    require(fc.wait_until([&]() { return fc.goto_calls == 6; }), "Waypoint 未进入 Mission");
    bus.publish(flight_control::events::kRcSmoothTakeover,
                flight_control::RcSmoothTakeoverEvent{7, 1000, "Mission", Clock::now()});
    {
        std::lock_guard<std::mutex> lock(fc.mutex);
        require(fc.hold_on_cleanup_calls == 5 && fc.status.flight_mode == "Hold",
                "非 Offboard 空中模式收到 RC 平滑接管必须直接切 Hold");
    }

    scheduler.stop();
    engine.stop();
}

}  // namespace

int main() {
    try {
        test_emergency_nodes_bypass_control_gate();
        test_emergency_preempts_px4_terminal_without_4s_wait();
        test_non_offboard_hold_on_replace_stop_and_geofence();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <variant>
#include <vector>

#include "camera/camera_control_api.h"
#include "communication/communication_api.h"
#include "communication/communication_events.h"
#include "core/config.h"
#include "core/event_bus.h"
#include "core/system_param_api.h"
#include "core/time_utils.h"
#include "flight_control/flight_control_api.h"
#include "flight_control/flight_control_events.h"
#include "state/state_store_api.h"
#include "target/target_store_api.h"
#include "task/geofence.h"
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

class FakeFlightControl final : public flight_control::FlightControlApi {
   public:
    mutable std::mutex mutex;
    bool can_advance = true;
    bool end_control_return = true;
    flight_control::FlightStatus status = []() {
        flight_control::FlightStatus s;
        s.connected = true;
        s.armed = true;
        s.in_air = true;
        s.landed_in_air = true;
        s.flight_mode = "Hold";
        s.link_generation = 1;
        return s;
    }();
    flight_control::OwnMotionState motion = []() {
        flight_control::OwnMotionState m;
        m.connected = true;
        m.in_air = true;
        m.position_valid = true;
        m.geoPos.latitude = 30.0;
        m.geoPos.longitude = 120.0;
        m.geoPos.height = 50.0F;
        m.geoPos.altitude = 100.0F;
        m.receive_time_s = 1.0;
        return m;
    }();
    std::optional<flight_control::TerminalGuidanceStatus> terminal_status;
    bool auto_confirm_px4_stop = true;
    int takeoff_calls = 0;
    int land_calls = 0;
    int rtl_calls = 0;
    int hold_calls = 0;
    int waypoint_calls = 0;
    int route_calls = 0;
    int clear_offboard_calls = 0;
    int discard_offboard_calls = 0;
    int stop_terminal_calls = 0;
    std::vector<common::GeoPoint> last_route;

    void set_height(float height_m, bool position_valid = true) {
        std::lock_guard<std::mutex> lock(mutex);
        motion.geoPos.height = height_m;
        motion.position_valid = position_valid;
    }

    void set_mode(const std::string& mode) {
        std::lock_guard<std::mutex> lock(mutex);
        status.flight_mode = mode;
    }

    bool control_can_advance() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return can_advance;
    }
    bool end_control(std::uint64_t, bool) override {
        std::lock_guard<std::mutex> lock(mutex);
        return end_control_return;
    }
    bool arm(std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        status.armed = true;
        return true;
    }
    bool disarm(std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        status.armed = false;
        return true;
    }
    bool takeoff(float height_m, std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++takeoff_calls;
        status.flight_mode = "Takeoff";
        status.in_air = true;
        status.on_ground = false;
        status.takeoff_altitude_m = height_m;
        return true;
    }
    bool land(std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++land_calls;
        status.flight_mode = "Land";
        return true;
    }
    bool return_to_launch(std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++rtl_calls;
        status.flight_mode = "ReturnToLaunch";
        return true;
    }
    bool hold(std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++hold_calls;
        status.flight_mode = "Hold";
        return true;
    }
    bool stop_motor(std::string&) override { return true; }
    bool goto_waypoint(const common::GeoPoint& point, std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++waypoint_calls;
        last_route = {point};
        status.flight_mode = "Mission";
        status.mission_current = 0;
        status.mission_total = 1;
        status.mission_progress_received = true;
        return true;
    }
    bool execute_route(const std::vector<common::GeoPoint>& points, std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++route_calls;
        last_route = points;
        status.flight_mode = "Mission";
        status.mission_current = 0;
        status.mission_total = static_cast<int>(points.size());
        status.mission_progress_received = true;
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
    bool stop_terminal_guidance(std::string&) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++stop_terminal_calls;
        if (auto_confirm_px4_stop && terminal_status) {
            terminal_status->state = flight_control::TerminalGuidanceState::NotStarted;
            terminal_status->received_at = Clock::now();
        }
        return true;
    }
    void discard_offboard_state() override {
        std::lock_guard<std::mutex> lock(mutex);
        ++discard_offboard_calls;
    }
    void clear_offboard() override {
        std::lock_guard<std::mutex> lock(mutex);
        ++clear_offboard_calls;
    }
    std::string link_state() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return status.connected ? "connected" : "disconnected";
    }
    flight_control::FlightStatus flight_status() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return status;
    }
    common::VehicleState own_state() const override {
        std::lock_guard<std::mutex> lock(mutex);
        common::VehicleState s;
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
    explicit FakeStateStore(FakeFlightControl& fc) : fc_(fc) {}
    common::VehicleState own_state() const override { return fc_.own_state(); }
    std::vector<common::VehicleState> peer_states() const override { return {}; }
    bool peer_state(const std::string&, common::VehicleState&) const override { return false; }
    state::GcsLinkState gcs_link() const override { return {}; }
    void update_own_state(const common::VehicleState&) override {}
    void update_peer_state(const common::VehicleState&) override {}
    void set_gcs_link_connected(bool) override {}

   private:
    FakeFlightControl& fc_;
};

class FakeSystemParam final : public core::SystemParamApi {
   public:
    common::SystemParam param{20.0};
    common::SystemParam current() const override { return param; }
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
    mutable std::mutex mutex;
    std::vector<bool> auto_lock_history;

    void submit_command(const common::PodCommand&, Clock::time_point) override {}
    void set_task_auto_lock_enabled(bool enabled) override {
        std::lock_guard<std::mutex> lock(mutex);
        auto_lock_history.push_back(enabled);
    }
    std::optional<common::PodState> pod_state() const override { return std::nullopt; }
    camera::PodOpticalState optical_state() const override { return {}; }
    bool tracking_valid() const override { return false; }
};

class FakeCommunication final : public communication::CommunicationApi {
   public:
    mutable std::mutex mutex;
    std::condition_variable cv;
    std::vector<common::Alert> alerts;
    std::vector<common::TaskState> states;

    bool sendToStation(const communication::OutgoingMessage& message) override {
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (const auto* alert = std::get_if<common::Alert>(&message)) {
                alerts.push_back(*alert);
            }
            if (const auto* state = std::get_if<common::TaskState>(&message)) {
                states.push_back(*state);
            }
        }
        cv.notify_all();
        return true;
    }
    bool sendToPlane(const std::string&, const communication::OutgoingMessage&) override { return false; }
    bool sendToAll(const communication::OutgoingMessage&) override { return false; }
    bool queryAgent(const std::string&, common::Message&, std::string&, int) override { return false; }

    std::vector<common::Alert> alerts_of(const std::string& type) const {
        std::lock_guard<std::mutex> lock(mutex);
        std::vector<common::Alert> out;
        for (const auto& alert : alerts) {
            if (alert.type == type) out.push_back(alert);
        }
        return out;
    }

    bool wait_alert_count(const std::string& type, std::size_t expected,
                          std::chrono::milliseconds timeout = std::chrono::milliseconds(2000)) {
        std::unique_lock<std::mutex> lock(mutex);
        return cv.wait_for(lock, timeout, [&]() {
            std::size_t count = 0;
            for (const auto& alert : alerts) {
                if (alert.type == type) ++count;
            }
            return count >= expected;
        });
    }
};

common::GeoPoint make_wp(float height_m) {
    common::GeoPoint p;
    p.latitude = 30.001;
    p.longitude = 120.001;
    p.height = height_m;
    p.altitude = height_m + 50.0F;
    return p;
}

void test_geofence_policy_unit() {
    task::Geofence disabled(task::GeofenceConfig{false, 250.0});
    flight_control::FlightStatus st;
    st.connected = true;
    st.in_air = true;
    flight_control::OwnMotionState high;
    high.connected = true;
    high.position_valid = true;
    high.geoPos.height = 300.0F;

    common::TaskInfo start_task{"t1", common::TaskCode::AntiUav, "", common::TaskAction::Start};
    common::Command high_wp;
    high_wp.commandId = "c1";
    high_wp.type = common::CommandType::Waypoint;
    high_wp.waypoints = {make_wp(320.0F)};
    std::string reason;
    require(disabled.check_task_start(start_task, st, high, 20.0, reason), "关闭围栏时任务应放行");
    require(disabled.check_command_start(high_wp, st, high, 20.0, reason), "关闭围栏时指令应放行");
    require(disabled.begin_task() == task::Geofence::RuntimePolicy::Exempt, "关闭围栏时运行策略应为 Exempt");
    require(disabled.evaluate(high, reason) == task::Geofence::EvalResult::Ok, "关闭围栏时运行期不应触发");

    task::Geofence fence(task::GeofenceConfig{true, 250.0});
    // 启动前校验：250 m 以上拒绝 AntiUav 与 Takeoff，拒绝目标 > 250 m 的 Waypoint / Route
    require(!fence.check_task_start(start_task, st, high, 20.0, reason) && reason.find("250.0") != std::string::npos,
            "当前高度超过 250 m 时应拒绝启动 AntiUav");

    common::TaskInfo stop_task = start_task;
    stop_task.taskAction = common::TaskAction::Stop;
    require(fence.check_task_start(stop_task, st, high, 20.0, reason), "TaskAction::Stop 绝不能被围栏拦截");

    flight_control::FlightStatus on_ground = st;
    on_ground.in_air = false;
    flight_control::OwnMotionState low = high;
    low.geoPos.height = 0.0F;
    require(!fence.check_task_start(start_task, on_ground, low, 260.0, reason),
            "地面启动 AntiUav 且 safeHeight_m > 250 m 时应拒绝");
    require(fence.check_task_start(start_task, on_ground, low, 20.0, reason),
            "地面启动 AntiUav 且 safeHeight_m <= 250 m 时应允许");

    // 全部安全/返回类指令即使在 300 m 也必须放行
    for (const auto type : {common::CommandType::Land, common::CommandType::RTL, common::CommandType::Hover,
                            common::CommandType::Arm, common::CommandType::Disarm, common::CommandType::StopMotor,
                            common::CommandType::SelfCheck}) {
        common::Command cmd;
        cmd.commandId = "safe";
        cmd.type = type;
        require(fence.check_command_start(cmd, st, high, 20.0, reason), "安全/返回指令在超限高度必须放行");
        require(fence.begin_command(type, high) == task::Geofence::RuntimePolicy::Exempt,
                "安全/返回指令运行期必须为 Exempt");
        require(fence.evaluate(high, reason) == task::Geofence::EvalResult::Ok, "安全/返回指令运行期不得触发围栏中止");
    }

    // Takeoff 校验
    common::Command takeoff;
    takeoff.commandId = "to";
    takeoff.type = common::CommandType::Takeoff;
    takeoff.takeoffHeight_m = 260.0F;
    require(!fence.check_command_start(takeoff, on_ground, low, 20.0, reason), "Takeoff > 250 m 应拒绝");
    takeoff.takeoffHeight_m = 0.0F;
    require(!fence.check_command_start(takeoff, on_ground, low, 260.0, reason), "Takeoff 回退 safeHeight_m > 250 m 应拒绝");
    takeoff.takeoffHeight_m = 50.0F;
    require(!fence.check_command_start(takeoff, st, high, 20.0, reason), "300 m 高空不允许执行 Takeoff");
    require(fence.check_command_start(takeoff, on_ground, low, 20.0, reason), "正常高度 Takeoff 应允许");

    // Waypoint / Route：超限高度启动但目标 <= 250 m 必须放行并进入 ReturningBelow
    common::Command desc_wp;
    desc_wp.commandId = "wp-down";
    desc_wp.type = common::CommandType::Waypoint;
    desc_wp.waypoints = {make_wp(120.0F)};
    require(fence.check_command_start(desc_wp, st, high, 20.0, reason),
            "处于 300 m 时目标 <= 250 m 的 Waypoint 必须放行返回");
    require(!fence.check_command_start(high_wp, st, low, 20.0, reason), "目标 > 250 m 的 Waypoint 应拒绝");

    common::Command bad_route;
    bad_route.commandId = "r-bad";
    bad_route.type = common::CommandType::Route;
    bad_route.waypoints = {make_wp(100.0F), make_wp(251.0F)};
    require(!fence.check_command_start(bad_route, st, low, 20.0, reason) && reason.find("第 2 个") != std::string::npos,
            "航线任一航点 > 250 m 应拒绝并标注序号");

    common::Command desc_route;
    desc_route.commandId = "r-down";
    desc_route.type = common::CommandType::Route;
    desc_route.waypoints = {make_wp(100.0F), make_wp(150.0F)};
    require(fence.check_command_start(desc_route, st, high, 20.0, reason),
            "处于 300 m 时全部航点 <= 250 m 的 Route 必须放行返回");

    // 非有限数不抢占原校验
    common::Command nan_wp;
    nan_wp.commandId = "wp-nan";
    nan_wp.type = common::CommandType::Waypoint;
    nan_wp.waypoints = {make_wp(std::numeric_limits<float>::quiet_NaN())};
    require(fence.check_command_start(nan_wp, st, low, 20.0, reason), "NaN 航点高度应交由原格式校验处理");

    // ReturningBelow 状态机：下降过程放行 -> 回落 <= 248 m 切 Strict -> 再次 > 250 m 触发 Breached
    require(fence.begin_command(common::CommandType::Waypoint, high) == task::Geofence::RuntimePolicy::ReturningBelow,
            "高空启动下降航点应进入 ReturningBelow");
    for (float h : {295.0F, 260.0F, 250.5F, 249.5F, 248.1F}) {
        high.geoPos.height = h;
        require(fence.evaluate(high, reason) == task::Geofence::EvalResult::Ok,
                "下降返回未低于迟滞阈值前不得误触发中止");
    }
    high.geoPos.height = 248.0F;
    require(fence.evaluate(high, reason) == task::Geofence::EvalResult::ReenteredSafeZone,
            "回落至 248.0 m 应退出 ReturningBelow 恢复 Strict");
    require(fence.policy() == task::Geofence::RuntimePolicy::Strict, "回落后策略应切回 Strict");
    high.geoPos.height = 250.1F;
    require(fence.evaluate(high, reason) == task::Geofence::EvalResult::Breached,
            "恢复 Strict 后再次超过 250.0 m 必须触发 Breached");

    // 无效位置遥测不误触发
    high.position_valid = false;
    require(fence.evaluate(high, reason) == task::Geofence::EvalResult::Ok, "position_valid=false 时不应触发围栏");
    high.position_valid = true;
    high.connected = false;
    require(fence.evaluate(high, reason) == task::Geofence::EvalResult::Ok, "飞控断连时不应触发围栏");
}

void test_engine_and_scheduler_integration() {
    core::AppConfig config;
    config.bt_update_rate_hz = 50;
    config.bt_node_timeout_ms = 60000;
    config.bt_mission_start_timeout_ms = 3000;
    config.bt_height_adjust_tolerance_m = 1.0;
    config.midcourse_target_history_size = 5;
    config.midcourse_target_timeout_ms = 60000;
    config.midcourse_reattack_following_on_failure = true;
    config.px4_terminal_stop_timeout_ms = 200;
    config.geofence_enabled = true;
    config.geofence_max_height_m = 250.0;

    core::EventBus bus;
    FakeFlightControl fc;
    FakeStateStore state_store(fc);
    FakeSystemParam sys_param;
    FakeTargetStore target_store;
    FakeCameraControl camera;
    FakeCommunication comm;

    task::TaskExecutionEngine engine(bus, config, fc, state_store, sys_param, target_store, camera);
    task::TaskScheduler scheduler(bus, config, &engine);
    scheduler.set_communication(comm);
    require(engine.start() && scheduler.start(), "引擎与调度器启动失败");

    auto send_task = [&](const std::string& id) {
        common::TaskInfo t{id, common::TaskCode::AntiUav, "", common::TaskAction::Start};
        bus.publish(communication::events::kTaskInfoReceived,
                    communication::ReceivedControl<common::TaskInfo>{t, Clock::now()});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "调度器等待任务派发空闲超时: " + id);
    };
    auto send_cmd = [&](const std::string& id, common::CommandType type, float takeoff_h = 20.0F,
                        std::vector<common::GeoPoint> wps = {}) {
        common::Command c;
        c.commandId = id;
        c.type = type;
        c.takeoffHeight_m = takeoff_h;
        c.waypoints = std::move(wps);
        bus.publish(communication::events::kCommandReceived,
                    communication::ReceivedControl<common::Command>{c, Clock::now()});
        require(scheduler.wait_idle_for(std::chrono::seconds(2)), "调度器等待指令派发空闲超时: " + id);
    };

    // 1. AntiUav 在 100 m 启动 -> 飞控切 Offboard -> 爬升至 255 m -> 立即中止并切 Hold/清 Offboard，不触发二次尾追
    fc.set_height(100.0F);
    fc.set_mode("Offboard");
    send_task("antiuav-breach");
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    fc.set_height(255.0F);
    require(comm.wait_alert_count("task_finished", 1),
            "AntiUav 超限后未上报 task_finished");
    {
        const auto gf_alerts = comm.alerts_of("geofence_triggered");
        const auto tf_alerts = comm.alerts_of("task_finished");
        require(gf_alerts.size() == 1 && gf_alerts.back().detail.find("antiuav-breach") != std::string::npos,
                "AntiUav 超限应上报 1 次 geofence_triggered");
        require(tf_alerts.size() == 1 && tf_alerts.back().detail.find("status=Aborted") != std::string::npos,
                "AntiUav 超限终态应为 Aborted");
        std::lock_guard<std::mutex> lock(comm.mutex);
        require(comm.states.size() == 1 && comm.states.back().status == common::TaskStatus::Aborted &&
                    comm.states.back().taskId == "antiuav-breach",
                "AntiUav 超限应上报一次 TaskState=Aborted");
    }
    require(scheduler.current_task_state().status == common::TaskStatus::None, "超限结束后调度器应恢复空闲");
    {
        std::lock_guard<std::mutex> lock(fc.mutex);
        require(fc.clear_offboard_calls >= 1, "AntiUav Offboard 超限应调用 clear_offboard");
        require(fc.hold_calls == 0, "Offboard 模式下由 clear_offboard 处理切 Hold，不应重复调用 hold()");
    }

    // 2. 当前仍在 255 m：启动 Land 返回安全高度，期间下发 AntiUav / 超限 Waypoint 被前置拒收且不中断 Land
    send_cmd("land-return", common::CommandType::Land);
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    require(fc.land_calls == 1, "255 m 高空下发 Land 必须被放行执行");
    require(comm.alerts_of("geofence_triggered").size() == 1, "Land 在 255 m 运行期间绝不能触发围栏中止");

    send_task("antiuav-rejected-high");
    send_cmd("wp-rejected-high", common::CommandType::Waypoint, 20.0F, {make_wp(280.0F)});
    require(comm.alerts_of("geofence_triggered").size() == 3, "超限高度拒绝任务与指令应各上报 1 次 geofence_triggered");
    require(comm.alerts_of("command_dispatch_failed").size() == 1, "被围栏拒绝的独立指令应上报 command_dispatch_failed");
    {
        const auto cf = comm.alerts_of("command_finished");
        require(cf.size() == 1 && cf.back().detail.find("指令未开始：commandId=wp-rejected-high") == 0,
                "被围栏拒绝的指令不应中断正在运行的 Land，也不应伪报开始");
    }

    // 3. 255 m 下发目标 120 m 的 Waypoint 下降返回 -> 放行执行，不会因当前 255 m 立即中止
    send_cmd("wp-descend", common::CommandType::Waypoint, 20.0F, {make_wp(120.0F)});
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    require(fc.waypoint_calls == 1, "255 m 下发目标 120 m 的 Waypoint 必须放行");
    require(comm.alerts_of("geofence_triggered").size() == 3, "下降返回期间在 255 m 不得触发围栏中止");

    // 下降回 240 m（回落安全区 <= 248 m，重新恢复 Strict），随后模拟异常爬升至 252 m -> 必须中止并显式调用 hold()
    fc.set_height(240.0F);
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    require(comm.alerts_of("geofence_triggered").size() == 3, "回落至 240 m 时航点应继续正常运行");
    const int hold_before_mission_breach = fc.hold_calls;
    fc.set_height(252.0F);
    require(comm.wait_alert_count("geofence_triggered", 4),
            "回落安全区后再次爬升超 250 m 必须触发围栏中止");
    require(fc.hold_calls == hold_before_mission_breach + 1, "Mission 模式超限必须显式调用 hold() 停止爬升");

    // 4. 处于 252 m 下发 RTL 与 Hover 均放行且不中止
    send_cmd("rtl-high", common::CommandType::RTL);
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    require(fc.rtl_calls == 1 && comm.alerts_of("geofence_triggered").size() == 4, "252 m 下发 RTL 必须放行且不中止");
    send_cmd("hover-high", common::CommandType::Hover);
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    require(comm.alerts_of("geofence_triggered").size() == 4, "252 m 下发 Hover 必须放行且不中止");

    // 5. 降至 150 m 后再次启动 AntiUav 恢复正常；PX4 末制导 Stop 确认超时时禁止强切 Hold
    fc.set_height(150.0F);
    fc.set_mode("Offboard");
    {
        std::lock_guard<std::mutex> lock(fc.mutex);
        fc.auto_confirm_px4_stop = false;
        flight_control::TerminalGuidanceStatus tg;
        tg.ready = true;
        tg.state = flight_control::TerminalGuidanceState::Striking;
        tg.link_generation = 1;
        tg.received_at = Clock::now();
        fc.terminal_status = tg;
    }
    const int hold_before_px4_timeout = fc.hold_calls;
    const int discard_before_px4_timeout = fc.discard_offboard_calls;
    send_task("antiuav-px4-stop-timeout");
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    fc.set_height(260.0F);
    require(comm.wait_alert_count("geofence_triggered", 5),
            "降至 150 m 后重启的 AntiUav 再次超 250 m 应触发围栏中止");
    {
        std::lock_guard<std::mutex> lock(fc.mutex);
        require(fc.discard_offboard_calls == discard_before_px4_timeout + 1,
                "PX4 末制导 Stop 超时应仅 discard_offboard_state");
        require(fc.hold_calls == hold_before_px4_timeout, "PX4 末制导 Stop 超时严禁强切 Hold");
    }

    scheduler.stop();
    engine.stop();
}

}  // namespace

int main() {
    try {
        test_geofence_policy_unit();
        test_engine_and_scheduler_integration();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

#include <behaviortree_cpp/action_node.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "camera/camera_control_api.h"
#include "core/config.h"
#include "core/event_bus.h"
#include "core/system_param_api.h"
#include "core/time_utils.h"
#include "flight_control/flight_control_api.h"
#include "state/state_store_api.h"
#include "target/target_store_api.h"
#include "task/nodes/anti_uav_intercept_node.h"
#include "task/nodes/e2e_controller.h"
#include "task/nodes/flight_action_node.h"
#include "task/nodes/onboard_terminal_controller.h"
#include "task/suicide_task_context.h"
#include "task/task_execution_engine.h"

namespace {

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

class FakeFlightControl final : public plane::flight_control::FlightControlApi {
   public:
    mutable std::mutex mutex;
    bool can_advance = true;
    plane::flight_control::FlightStatus status = []() {
        plane::flight_control::FlightStatus s;
        s.connected = true;
        s.armed = true;
        s.in_air = true;
        s.flight_mode = "Offboard";
        s.link_generation = 1;
        return s;
    }();
    plane::flight_control::OwnMotionState motion = []() {
        plane::flight_control::OwnMotionState m;
        m.connected = true;
        m.in_air = true;
        m.position_valid = true;
        m.geoPos.latitude = 30.0;
        m.geoPos.longitude = 120.0;
        m.geoPos.height = 50.0F;
        m.geoPos.altitude = 100.0F;
        m.vn_m_s = 12.0;
        m.ve_m_s = -3.0;
        m.vd_m_s = 0.0;
        m.yaw_deg = 25.0;
        m.body_rate_valid = true;
        m.receive_time_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        return m;
    }();
    std::atomic<int> set_ned_velocity_calls{0};
    std::atomic<int> clear_offboard_calls{0};
    std::atomic<int> discard_offboard_calls{0};
    std::atomic<int> set_body_rate_calls{0};
    std::atomic<int> set_accel_calls{0};
    std::atomic<int> start_terminal_calls{0};
    std::atomic<int> stop_terminal_calls{0};
    bool fail_set_ned_velocity = false;
    plane::flight_control::RcSwitchState rc_switch_state = plane::flight_control::RcSwitchState::Unknown;
    plane::common::NedVelocity last_velocity{};
    std::optional<plane::flight_control::TerminalGuidanceStatus> terminal_status;
    std::function<void(int)> on_stop_terminal;
    std::vector<std::string> timeline;

    bool control_can_advance() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return can_advance;
    }
    plane::flight_control::RcSwitchState rc_smooth_takeover_switch_state() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return rc_switch_state;
    }
    bool arm(std::string&) override { return true; }
    bool disarm(std::string&) override { return true; }
    bool takeoff(float, std::string&) override { return true; }
    bool land(std::string&) override { return true; }
    bool return_to_launch(std::string&) override { return true; }
    bool hold(std::string&) override { return true; }
    bool stop_motor(std::string&) override { return true; }
    bool goto_waypoint(const plane::common::GeoPoint&, std::string&) override { return true; }
    bool execute_route(const std::vector<plane::common::GeoPoint>&, std::string&) override { return true; }
    bool set_ned_velocity(const plane::common::NedVelocity& vel, std::string& error) override {
        std::lock_guard<std::mutex> lock(mutex);
        ++set_ned_velocity_calls;
        if (fail_set_ned_velocity) {
            error = "模拟速度保活下发失败";
            return false;
        }
        last_velocity = vel;
        return true;
    }
    bool set_ned_velocity_acceleration(const plane::common::VelocityCommand&, double, std::string&) override {
        return true;
    }
    bool set_attitude(const plane::flight_control::AttitudeSetpoint&, std::string&) override { return true; }
    bool set_body_rate_thrust(const plane::flight_control::BodyRateThrustSetpoint&, std::string&) override {
        ++set_body_rate_calls;
        return true;
    }
    bool set_acceleration_ned(const plane::common::AccelerationCommand&, std::string&) override {
        ++set_accel_calls;
        return true;
    }
    bool get_cached_flight_control_params(plane::flight_control::FlightControlParams&, std::string&) const override {
        return true;
    }
    std::optional<plane::flight_control::TerminalGuidanceStatus> terminal_guidance_status() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return terminal_status;
    }
    bool start_terminal_guidance(std::uint64_t, std::string&) override {
        ++start_terminal_calls;
        return true;
    }
    bool stop_terminal_guidance(std::string&) override {
        const int count = ++stop_terminal_calls;
        std::function<void(int)> cb;
        {
            std::lock_guard<std::mutex> lock(mutex);
            timeline.push_back("stop");
            cb = on_stop_terminal;
        }
        if (cb) {
            cb(count);
        }
        return true;
    }
    void discard_offboard_state() override {
        std::lock_guard<std::mutex> lock(mutex);
        ++discard_offboard_calls;
        timeline.push_back("discard_offboard");
    }
    void clear_offboard() override {
        std::lock_guard<std::mutex> lock(mutex);
        ++clear_offboard_calls;
        timeline.push_back("clear_offboard");
    }
    std::string link_state() const override { return "connected"; }
    plane::flight_control::FlightStatus flight_status() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return status;
    }
    plane::flight_control::OwnMotionState own_motion_state() const override {
        std::lock_guard<std::mutex> lock(mutex);
        auto copy = motion;
        copy.receive_time_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        return copy;
    }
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

class FakeTargetStore final : public plane::target::TargetStoreApi {
   public:
    plane::common::GcsTarget target = []() {
        plane::common::GcsTarget t;
        t.trackId = "T-01";
        t.timestamp_ms = 1700000001000LL;
        t.geoPos.latitude = 30.001;
        t.geoPos.longitude = 120.0;
        t.geoPos.height = 50.0F;
        t.geoPos.altitude = 100.0F;
        return t;
    }();

    std::vector<plane::common::GcsTarget> gcs_targets() const override { return {target}; }
    bool gcs_target(const std::string& track_id, plane::common::GcsTarget& out) const override {
        if (track_id != target.trackId) return false;
        out = target;
        return true;
    }
    std::vector<plane::common::GcsTarget> gcs_target_history(const std::string& track_id) const override {
        if (track_id != target.trackId) return {};
        return {target};
    }
    std::optional<std::int64_t> gcs_target_last_received_ms(const std::string&) const override {
        return plane::core::now_ms();
    }
    std::uint64_t gcs_target_revision() const override { return 1; }
    plane::target::GcsTargetUpdates gcs_target_updates_after(const std::string& track_id,
                                                             std::uint64_t) const override {
        plane::target::GcsTargetUpdates out;
        if (track_id == target.trackId) {
            out.history = {target};
            out.last_received_ms = plane::core::now_ms();
        }
        return out;
    }
    std::uint64_t prepare_task_targets(const std::string&, const std::vector<plane::common::GcsTarget>&,
                                       std::optional<std::uint64_t>) override {
        return 0;
    }
    void set_required_gcs_target(std::optional<std::string>) override {}
    void lock_required_gcs_target(const std::string&) override {}
};

class FakeCameraControl final : public plane::camera::CameraControlApi {
   public:
    mutable std::mutex mutex;
    plane::camera::PodOpticalState optical;
    std::vector<bool> auto_lock_history;

    void submit_command(const plane::common::PodCommand&, std::chrono::steady_clock::time_point) override {}
    void set_task_auto_lock_enabled(bool enabled) override {
        std::lock_guard<std::mutex> lock(mutex);
        auto_lock_history.push_back(enabled);
    }
    std::optional<plane::common::PodState> pod_state() const override { return std::nullopt; }
    plane::camera::PodOpticalState optical_state() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return optical;
    }
    bool tracking_valid() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return optical.connected && optical.tracking_valid;
    }
};

/// 模拟行为树子节点，按脚本顺序返回状态并记录观测到的轮次与交班信号。
class ScriptedActionNode final : public BT::StatefulActionNode {
   public:
    struct Step {
        BT::NodeStatus status = BT::NodeStatus::SUCCESS;
        std::string failure_detail;
        bool failure_retryable = false;
    };

    ScriptedActionNode(const std::string& name, const BT::NodeConfig& config,
                       plane::task::SuicideTaskContext* context, std::vector<Step> steps,
                       std::vector<plane::core::MidcourseHandoverSignal>* seen_signals = nullptr,
                       std::vector<int>* seen_attempts = nullptr)
        : BT::StatefulActionNode(name, config),
          context_(context),
          steps_(std::move(steps)),
          seen_signals_(seen_signals),
          seen_attempts_(seen_attempts) {}

    static BT::PortsList providedPorts() { return {}; }

   protected:
    BT::NodeStatus onStart() override {
        if (seen_signals_ != nullptr) seen_signals_->push_back(context_->activeHandoverSignal);
        if (seen_attempts_ != nullptr) seen_attempts_->push_back(context_->attackAttempt);
        if (config().blackboard) {
            config().blackboard->set("current_node", std::string(name()));
            config().blackboard->set(plane::task::FlightActionNode::kFailureDetail, std::string{});
            config().blackboard->set(plane::task::FlightActionNode::kFailureRetryable, false);
        }
        return run_step();
    }

    BT::NodeStatus onRunning() override { return run_step(); }
    void onHalted() override {}

   private:
    BT::NodeStatus run_step() {
        if (step_index_ >= steps_.size()) {
            return BT::NodeStatus::FAILURE;
        }
        const Step step = steps_[step_index_++];
        if (step.status == BT::NodeStatus::FAILURE && config().blackboard) {
            config().blackboard->set(plane::task::FlightActionNode::kFailureDetail, step.failure_detail);
            config().blackboard->set(plane::task::FlightActionNode::kFailureRetryable, step.failure_retryable);
        }
        return step.status;
    }

    plane::task::SuicideTaskContext* context_ = nullptr;
    std::vector<Step> steps_;
    std::size_t step_index_ = 0;
    std::vector<plane::core::MidcourseHandoverSignal>* seen_signals_ = nullptr;
    std::vector<int>* seen_attempts_ = nullptr;
};

BT::NodeConfig make_config() {
    BT::NodeConfig cfg;
    cfg.blackboard = BT::Blackboard::create();
    return cfg;
}

void test_intercept_node_headon_fail_then_following_reattack() {
    plane::core::AppConfig app_config;
    app_config.midcourse_handover_signal = plane::core::MidcourseHandoverSignal::HandoverReady;
    app_config.midcourse_enter_on_handover = true;
    app_config.midcourse_reattack_following_on_failure = true;

    FakeFlightControl flight;
    plane::task::SuicideTaskContext ctx;
    ctx.targetTrackId = "T-01";
    ctx.activeHandoverSignal = app_config.midcourse_handover_signal;
    ctx.attackAttempt = 1;

    auto bt_cfg = make_config();
    int prepare_calls = 0;
    std::vector<plane::core::MidcourseHandoverSignal> midcourse_signals;
    std::vector<int> midcourse_attempts;
    std::vector<plane::core::MidcourseHandoverSignal> terminal_signals;
    std::vector<int> terminal_attempts;

    plane::task::AntiUavInterceptNode intercept(
        "AntiUavIntercept", bt_cfg, &flight, &app_config, &ctx, [&](std::string&) {
            ++prepare_calls;
            return true;
        });
    ScriptedActionNode midcourse(
        "Midcourse", bt_cfg, &ctx,
        {{BT::NodeStatus::SUCCESS, {}, false}, {BT::NodeStatus::RUNNING, {}, false}, {BT::NodeStatus::SUCCESS, {}, false}},
        &midcourse_signals, &midcourse_attempts);
    ScriptedActionNode terminal(
        "TerminalGuidance", bt_cfg, &ctx,
        {{BT::NodeStatus::RUNNING, {}, false},
         {BT::NodeStatus::FAILURE, "首轮迎头末制导失锁", true},
         {BT::NodeStatus::FAILURE, "二次尾追末制导失败", true}},
        &terminal_signals, &terminal_attempts);
    intercept.addChild(&midcourse);
    intercept.addChild(&terminal);

    // Tick 1: Midcourse(attempt=1, handover_ready) SUCCESS -> 同拍进入 Terminal RUNNING
    require(intercept.executeTick() == BT::NodeStatus::RUNNING, "Tick 1 应进入首轮末制导 RUNNING");
    require(midcourse_signals.size() == 1 &&
                midcourse_signals[0] == plane::core::MidcourseHandoverSignal::HandoverReady,
            "首轮中制导必须使用 handover_ready");
    require(terminal_attempts.size() == 1 && terminal_attempts[0] == 1, "首轮末制导应为第 1 轮");

    // Tick 2: 首轮末制导返回可重攻 FAILURE -> 触发回合间清理，切为 following 并返回 RUNNING
    require(intercept.executeTick() == BT::NodeStatus::RUNNING, "首轮迎头可重攻失败后应返回 RUNNING 转二次尾追");
    require(prepare_calls == 1, "应执行一次回合间清理");
    require(ctx.activeHandoverSignal == plane::core::MidcourseHandoverSignal::Following,
            "二次重攻必须将交班信号切换为 following");
    require(ctx.attackAttempt == 2, "二次重攻轮次应递增为 2");

    // Tick 3: 二次中制导启动，返回 RUNNING，黑板 current_node 回切 Midcourse
    require(intercept.executeTick() == BT::NodeStatus::RUNNING, "Tick 3 应处于二次中制导 RUNNING");
    require(midcourse_signals.size() == 2 &&
                midcourse_signals[1] == plane::core::MidcourseHandoverSignal::Following,
            "二次中制导必须使用 following");
    require(midcourse_attempts.size() == 2 && midcourse_attempts[1] == 2, "二次中制导应为第 2 轮");
    std::string current_node;
    require(bt_cfg.blackboard->get("current_node", current_node) && current_node == "Midcourse",
            "切回二次中制导后 current_node 必须回切为 Midcourse");

    // Tick 4: 二次中制导 SUCCESS -> 二次末制导 FAILURE -> 已用完重攻次数，必须返回 FAILURE
    require(intercept.executeTick() == BT::NodeStatus::FAILURE, "二次尾追失败后不得继续循环，必须返回 FAILURE");
    require(prepare_calls == 1, "二次尾追失败不得再次调用回合间清理");
    std::string detail;
    require(bt_cfg.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                detail == "二次尾追末制导失败",
            "应保留二次尾追失败详情");
}

void test_intercept_node_non_retryable_and_midcourse_failure() {
    plane::core::AppConfig app_config;
    app_config.midcourse_handover_signal = plane::core::MidcourseHandoverSignal::HandoverReady;
    app_config.midcourse_enter_on_handover = true;
    app_config.midcourse_reattack_following_on_failure = true;

    // 1) 首轮 Midcourse 自身失败不触发重攻
    {
        FakeFlightControl flight;
        plane::task::SuicideTaskContext ctx;
        ctx.activeHandoverSignal = app_config.midcourse_handover_signal;
        ctx.attackAttempt = 1;
        auto bt_cfg = make_config();
        int prepare_calls = 0;
        plane::task::AntiUavInterceptNode intercept(
            "AntiUavIntercept", bt_cfg, &flight, &app_config, &ctx, [&](std::string&) {
                ++prepare_calls;
                return true;
            });
        ScriptedActionNode midcourse("Midcourse", bt_cfg, &ctx,
                                     {{BT::NodeStatus::FAILURE, "雷达目标超时", true}});
        ScriptedActionNode terminal("TerminalGuidance", bt_cfg, &ctx, {});
        intercept.addChild(&midcourse);
        intercept.addChild(&terminal);
        require(intercept.executeTick() == BT::NodeStatus::FAILURE, "中制导失败必须立即返回 FAILURE");
        require(prepare_calls == 0 && ctx.attackAttempt == 1, "中制导失败不得触发二次尾追");
    }

    // 2) 末制导不可重攻失败（如飞控断连）不触发重攻
    {
        FakeFlightControl flight;
        plane::task::SuicideTaskContext ctx;
        ctx.activeHandoverSignal = app_config.midcourse_handover_signal;
        ctx.attackAttempt = 1;
        auto bt_cfg = make_config();
        int prepare_calls = 0;
        plane::task::AntiUavInterceptNode intercept(
            "AntiUavIntercept", bt_cfg, &flight, &app_config, &ctx, [&](std::string&) {
                ++prepare_calls;
                return true;
            });
        ScriptedActionNode midcourse("Midcourse", bt_cfg, &ctx, {{BT::NodeStatus::SUCCESS, {}, false}});
        ScriptedActionNode terminal("TerminalGuidance", bt_cfg, &ctx,
                                    {{BT::NodeStatus::FAILURE, "飞控连接断开", false}});
        intercept.addChild(&midcourse);
        intercept.addChild(&terminal);
        require(intercept.executeTick() == BT::NodeStatus::FAILURE, "不可重攻的末制导失败必须立即返回 FAILURE");
        require(prepare_calls == 0 && ctx.attackAttempt == 1, "不可重攻失败不得触发二次尾追");
    }

    // 3) reattack_following_on_failure = false 时不触发重攻
    {
        auto disabled_cfg = app_config;
        disabled_cfg.midcourse_reattack_following_on_failure = false;
        FakeFlightControl flight;
        plane::task::SuicideTaskContext ctx;
        ctx.activeHandoverSignal = disabled_cfg.midcourse_handover_signal;
        ctx.attackAttempt = 1;
        auto bt_cfg = make_config();
        int prepare_calls = 0;
        plane::task::AntiUavInterceptNode intercept(
            "AntiUavIntercept", bt_cfg, &flight, &disabled_cfg, &ctx, [&](std::string&) {
                ++prepare_calls;
                return true;
            });
        ScriptedActionNode midcourse("Midcourse", bt_cfg, &ctx, {{BT::NodeStatus::SUCCESS, {}, false}});
        ScriptedActionNode terminal("TerminalGuidance", bt_cfg, &ctx,
                                    {{BT::NodeStatus::FAILURE, "迎头失锁", true}});
        intercept.addChild(&midcourse);
        intercept.addChild(&terminal);
        require(intercept.executeTick() == BT::NodeStatus::FAILURE, "关闭重攻开关时应直接失败");
        require(prepare_calls == 0, "关闭重攻开关不得调用回合间清理");
    }

    // 4) 首轮本身就是 following 时不触发重攻
    {
        auto following_cfg = app_config;
        following_cfg.midcourse_handover_signal = plane::core::MidcourseHandoverSignal::Following;
        FakeFlightControl flight;
        plane::task::SuicideTaskContext ctx;
        ctx.activeHandoverSignal = following_cfg.midcourse_handover_signal;
        ctx.attackAttempt = 1;
        auto bt_cfg = make_config();
        int prepare_calls = 0;
        plane::task::AntiUavInterceptNode intercept(
            "AntiUavIntercept", bt_cfg, &flight, &following_cfg, &ctx, [&](std::string&) {
                ++prepare_calls;
                return true;
            });
        ScriptedActionNode midcourse("Midcourse", bt_cfg, &ctx, {{BT::NodeStatus::SUCCESS, {}, false}});
        ScriptedActionNode terminal("TerminalGuidance", bt_cfg, &ctx,
                                    {{BT::NodeStatus::FAILURE, "尾追失锁", true}});
        intercept.addChild(&midcourse);
        intercept.addChild(&terminal);
        require(intercept.executeTick() == BT::NodeStatus::FAILURE, "首轮已是 following 时失败应直接结束");
        require(prepare_calls == 0, "首轮已是 following 不得触发二次重攻");
    }

    // 5) 回合间清理失败（例如 PX4 Stop 确认超时）必须直接失败并记录原因
    {
        FakeFlightControl flight;
        plane::task::SuicideTaskContext ctx;
        ctx.activeHandoverSignal = app_config.midcourse_handover_signal;
        ctx.attackAttempt = 1;
        auto bt_cfg = make_config();
        plane::task::AntiUavInterceptNode intercept(
            "AntiUavIntercept", bt_cfg, &flight, &app_config, &ctx, [](std::string& err) {
                err = "飞控末制导 Stop 复位确认超时";
                return false;
            });
        ScriptedActionNode midcourse("Midcourse", bt_cfg, &ctx, {{BT::NodeStatus::SUCCESS, {}, false}});
        ScriptedActionNode terminal("TerminalGuidance", bt_cfg, &ctx,
                                    {{BT::NodeStatus::FAILURE, "迎头打击失败", true}});
        intercept.addChild(&midcourse);
        intercept.addChild(&terminal);
        require(intercept.executeTick() == BT::NodeStatus::FAILURE, "回合间清理失败必须返回 FAILURE");
        std::string detail;
        require(bt_cfg.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                    detail.find("Stop 复位确认超时") != std::string::npos,
                "回合间清理失败原因应写入 failure_detail");
        require(ctx.attackAttempt == 1, "回合间清理失败不得推进轮次");
    }
}

void test_onboard_terminal_reattack_keeps_offboard_alive() {
    plane::core::AppConfig config;
    config.anti_uav_guidance_mode = plane::core::AntiUavGuidanceMode::MidcourseOnboardTerminal;
    config.pod_model = "aisheng-d75";
    config.onboard_terminal_config_file = "lib/terminal_two_axis_gimbal.ini";
    config.onboard_terminal_control_rate_hz = 50;
    config.onboard_terminal_timeout_ms = 5000;

    // 1) reattack_fallback_armed = true：激活瞬间导引头失锁，应返回 retryable=true 且发速度保活、不调 clear_offboard
    {
        FakeFlightControl flight;
        FakeCameraControl camera;
        camera.optical.connected = true;
        camera.optical.tracking_valid = false;
        plane::task::OnboardTerminalController controller(config, flight, camera);
        std::string error;
        require(controller.begin_standby(error), "OnboardTerminal begin_standby 失败: " + error);
        bool retryable = false;
        const bool activated = controller.activate(error, /*reattack_fallback_armed=*/true, &retryable);
        require(!activated, "导引头未锁定时 activate 应返回 false");
        require(retryable, "武装二次尾追时激活瞬间失锁应标记 retryable=true");
        require(flight.set_ned_velocity_calls.load() >= 1, "可重攻失败应立即下发 Offboard 速度保活");
        require(flight.clear_offboard_calls.load() == 0, "可重攻失败不得抢先调用 clear_offboard 切 Hold");
        controller.stop();
    }

    // 2) reattack_fallback_armed = false：保持原行为立即 clear_offboard 且 retryable=false
    {
        FakeFlightControl flight;
        FakeCameraControl camera;
        camera.optical.connected = true;
        camera.optical.tracking_valid = false;
        plane::task::OnboardTerminalController controller(config, flight, camera);
        std::string error;
        require(controller.begin_standby(error), "OnboardTerminal begin_standby 失败: " + error);
        bool retryable = true;
        const bool activated = controller.activate(error, /*reattack_fallback_armed=*/false, &retryable);
        require(!activated, "导引头未锁定时 activate 应返回 false");
        require(!retryable, "未武装二次尾追时不应标记 retryable");
        require(flight.clear_offboard_calls.load() == 1, "未武装二次尾追时应调用 clear_offboard 切 Hold");
        controller.stop();
    }
}

std::string resolve_manifest_seeker_model(const std::string& ini_path) {
    std::ifstream in(ini_path);
    if (!in.is_open()) return {};
    auto trim = [](const std::string& s) {
        std::size_t b = 0;
        while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
        std::size_t e = s.size();
        while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
        return s.substr(b, e - b);
    };
    std::string section;
    std::string line;
    int line_no = 0;
    while (std::getline(in, line)) {
        ++line_no;
        if (line_no == 1 && line.size() >= 3 && static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB && static_cast<unsigned char>(line[2]) == 0xBF) {
            line.erase(0, 3);
        }
        line = trim(line);
        if (line.empty() || line[0] == '#' || line[0] == ';') continue;
        if (line[0] == '[') {
            const std::size_t close = line.find(']');
            if (close != std::string::npos) section = trim(line.substr(1, close - 1));
            continue;
        }
        if (section != "e2e") continue;
        const std::size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        if (trim(line.substr(0, eq)) == "seeker") {
            std::string value = line.substr(eq + 1);
            for (std::size_t i = 0; i < value.size(); ++i) {
                if (value[i] == '#' || value[i] == ';') {
                    value.resize(i);
                    break;
                }
            }
            value = trim(value);
            if (value.find('/') != std::string::npos ||
                (value.size() >= 4 && value.compare(value.size() - 4, 4, ".ini") == 0)) {
                return std::filesystem::path(value).stem().string();
            }
            return value;
        }
    }
    return {};
}

void test_e2e_reattack_keeps_offboard_alive(const std::string& e2e_config_path) {
    const std::string seeker_model = resolve_manifest_seeker_model(e2e_config_path);
    plane::core::AppConfig config;
    config.anti_uav_guidance_mode = plane::core::AntiUavGuidanceMode::MidcourseE2e;
    config.pod_model = seeker_model.empty() ? "aisheng-d75" : seeker_model;
    config.e2e_config_file = e2e_config_path;
    config.e2e_warmup_duration_ms = 50;
    config.e2e_terminal_timeout_ms = 5000;
    config.e2e_optical_loss_timeout_ms = 80;
    config.midcourse_target_timeout_ms = 5000;
    config.log_dir = "/tmp/anti_uav_reattack_test_logs";

    // 1) reattack_fallback_armed = true：光学失锁超时应标记 retryable=true 且保持 Offboard 速度保活
    {
        FakeFlightControl flight;
        FakeStateStore states;
        FakeTargetStore targets;
        FakeCameraControl camera;
        camera.optical.connected = true;
        camera.optical.tracking_valid = true;
        camera.optical.frame_sequence = 1;
        camera.optical.sample_monotonic_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        camera.optical.gimbal = plane::camera::PodGimbalState{};

        plane::task::E2eController controller(config, flight, states, targets, camera);
        std::string error;
        require(controller.begin_prewarm("T-01", 0, error), "E2E begin_prewarm 失败: " + error);
        std::this_thread::sleep_for(std::chrono::milliseconds(70));
        require(controller.activate_or_begin("T-01", 0, error, /*reattack_fallback_armed=*/true),
                "E2E activate_or_begin 失败: " + error);
        {
            std::lock_guard<std::mutex> lock(camera.mutex);
            camera.optical.tracking_valid = false;
            ++camera.optical.frame_sequence;
        }
        bool failed = false;
        bool retryable = false;
        for (int i = 0; i < 40; ++i) {
            if (controller.poll(error, &retryable) == plane::task::E2eController::Status::Failure) {
                failed = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        require(failed, "E2E 光学失锁超时应触发 Failure");
        require(retryable, "武装二次尾追时 E2E 光学失锁超时应标记 retryable=true");
        require(flight.set_ned_velocity_calls.load() >= 1, "E2E 可重攻失败应立即下发 Offboard 速度保活");
        require(flight.clear_offboard_calls.load() == 0, "E2E 可重攻失败不得抢先调用 clear_offboard 切 Hold");
        controller.stop();
    }

    // 2) reattack_fallback_armed = false：光学失锁超时应立即 clear_offboard 且 retryable=false
    {
        FakeFlightControl flight;
        FakeStateStore states;
        FakeTargetStore targets;
        FakeCameraControl camera;
        camera.optical.connected = true;
        camera.optical.tracking_valid = true;
        camera.optical.frame_sequence = 1;
        camera.optical.sample_monotonic_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        camera.optical.gimbal = plane::camera::PodGimbalState{};

        plane::task::E2eController controller(config, flight, states, targets, camera);
        std::string error;
        require(controller.begin_prewarm("T-01", 0, error), "E2E begin_prewarm 失败: " + error);
        std::this_thread::sleep_for(std::chrono::milliseconds(70));
        require(controller.activate_or_begin("T-01", 0, error, /*reattack_fallback_armed=*/false),
                "E2E activate_or_begin 失败: " + error);
        {
            std::lock_guard<std::mutex> lock(camera.mutex);
            camera.optical.tracking_valid = false;
            ++camera.optical.frame_sequence;
        }
        bool failed = false;
        bool retryable = true;
        for (int i = 0; i < 40; ++i) {
            if (controller.poll(error, &retryable) == plane::task::E2eController::Status::Failure) {
                failed = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        require(failed, "E2E 光学失锁超时应触发 Failure");
        require(!retryable, "未武装二次尾追时 E2E 失锁超时不得标记 retryable");
        require(flight.clear_offboard_calls.load() >= 1, "未武装二次尾追时 E2E 失锁超时应调用 clear_offboard 切 Hold");
        controller.stop();
    }

    // 3) 激活瞬间导引头失锁：武装二次尾追时应返回 retryable=true 且保活；未武装时应显式 clear_offboard 且 retryable=false
    {
        FakeFlightControl flight;
        FakeStateStore states;
        FakeTargetStore targets;
        FakeCameraControl camera;
        camera.optical.connected = true;
        camera.optical.tracking_valid = false;
        camera.optical.frame_sequence = 1;
        camera.optical.sample_monotonic_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        camera.optical.gimbal = plane::camera::PodGimbalState{};

        plane::task::E2eController controller(config, flight, states, targets, camera);
        std::string error;
        require(controller.begin_prewarm("T-01", 0, error), "E2E begin_prewarm 失败: " + error);
        std::this_thread::sleep_for(std::chrono::milliseconds(70));
        bool retryable = false;
        require(!controller.activate_or_begin("T-01", 0, error, /*reattack_fallback_armed=*/true, &retryable),
                "激活瞬间导引头失锁应拒绝激活");
        require(retryable, "武装二次尾追时 E2E 激活瞬间失锁应返回 retryable=true");
        require(flight.set_ned_velocity_calls.load() >= 1, "武装二次尾追时激活瞬间失锁应下发速度保活");
        require(flight.clear_offboard_calls.load() == 0, "武装二次尾追时激活瞬间失锁不得切 Hold");
        controller.stop();
    }
    {
        FakeFlightControl flight;
        FakeStateStore states;
        FakeTargetStore targets;
        FakeCameraControl camera;
        camera.optical.connected = true;
        camera.optical.tracking_valid = false;
        camera.optical.frame_sequence = 1;
        camera.optical.sample_monotonic_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        camera.optical.gimbal = plane::camera::PodGimbalState{};

        plane::task::E2eController controller(config, flight, states, targets, camera);
        std::string error;
        require(controller.begin_prewarm("T-01", 0, error), "E2E begin_prewarm 失败: " + error);
        std::this_thread::sleep_for(std::chrono::milliseconds(70));
        bool retryable = true;
        require(!controller.activate_or_begin("T-01", 0, error, /*reattack_fallback_armed=*/false, &retryable),
                "激活瞬间导引头失锁应拒绝激活");
        require(!retryable, "未武装二次尾追时激活瞬间失锁不得返回 retryable=true");
        require(flight.clear_offboard_calls.load() >= 1, "未武装二次尾追时激活瞬间失锁应显式调用 clear_offboard");
        controller.stop();
    }
}

class FakeSystemParam final : public plane::core::SystemParamApi {
   public:
    plane::common::SystemParam current() const override {
        plane::common::SystemParam param;
        param.safeHeight_m = 20.0;
        return param;
    }
};

void test_px4_terminal_cleanup_order_and_timeout() {
    using plane::flight_control::TerminalGuidanceState;
    using plane::flight_control::TerminalGuidanceStatus;

    auto make_engine_config = [](int stop_timeout_ms) {
        plane::core::AppConfig cfg;
        cfg.anti_uav_guidance_mode = plane::core::AntiUavGuidanceMode::MidcoursePx4Terminal;
        cfg.pod_model = "jielian_a2416a";
        cfg.bt_update_rate_hz = 20;
        cfg.midcourse_target_history_size = 5;
        cfg.midcourse_target_timeout_ms = 5000;
        cfg.midcourse_init_timeout_ms = 5000;
        cfg.px4_terminal_stop_timeout_ms = stop_timeout_ms;
        return cfg;
    };

    // 1) 飞控处于 Striking：退出清理必须先发 Stop 并收到新 NotStarted 确认后，才允许调用 clear_offboard（Hold）
    {
        plane::core::EventBus bus;
        const auto cfg = make_engine_config(/*stop_timeout_ms=*/2000);
        FakeFlightControl flight;
        FakeStateStore states;
        FakeSystemParam sys_param;
        FakeTargetStore targets;
        FakeCameraControl camera;
        flight.terminal_status = TerminalGuidanceStatus{true, 0x0F, TerminalGuidanceState::Striking, 1,
                                                        std::chrono::steady_clock::now()};
        flight.on_stop_terminal = [&flight](int count) {
            if (count == 2) {
                std::lock_guard<std::mutex> lock(flight.mutex);
                flight.terminal_status = TerminalGuidanceStatus{false, 0, TerminalGuidanceState::NotStarted, 1,
                                                                std::chrono::steady_clock::now()};
                flight.timeline.push_back("px4_not_started");
            }
        };

        plane::task::TaskExecutionEngine engine(bus, cfg, flight, states, sys_param, targets, camera);
        engine.start();
        plane::common::TaskInfo task;
        task.taskId = "task-cleanup-order";
        task.taskCode = plane::common::TaskCode::AntiUav;
        task.taskAction = plane::common::TaskAction::Start;
        task.targetTrackId = "T-01";
        std::string error;
        require(engine.start(1, task, error), "启动反无任务失败: " + error);
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        require(engine.abort(false), "中止任务失败");
        engine.stop();

        require(flight.stop_terminal_calls.load() >= 2, "确认前应继续重发 Stop");
        require(flight.clear_offboard_calls.load() == 1, "收到 NotStarted 确认后应调用 clear_offboard");
        require(flight.discard_offboard_calls.load() == 0, "Stop 已确认时不应走 discard_offboard_state");
        std::lock_guard<std::mutex> lock(flight.mutex);
        auto it_not_started = std::find(flight.timeline.begin(), flight.timeline.end(), "px4_not_started");
        auto it_clear = std::find(flight.timeline.begin(), flight.timeline.end(), "clear_offboard");
        require(it_not_started != flight.timeline.end() && it_clear != flight.timeline.end() &&
                    it_not_started < it_clear,
                "必须先收到 NotStarted 确认再调用 clear_offboard 切 Hold");
    }

    // 2) 飞控持续 Striking 永不回 NotStarted：必须至少重发 3 次 Stop，超时后严禁调用 clear_offboard，只能 discard_offboard_state
    {
        plane::core::EventBus bus;
        const auto cfg = make_engine_config(/*stop_timeout_ms=*/220);
        FakeFlightControl flight;
        FakeStateStore states;
        FakeSystemParam sys_param;
        FakeTargetStore targets;
        FakeCameraControl camera;
        flight.terminal_status = TerminalGuidanceStatus{true, 0x0F, TerminalGuidanceState::Striking, 1,
                                                        std::chrono::steady_clock::now()};

        plane::task::TaskExecutionEngine engine(bus, cfg, flight, states, sys_param, targets, camera);
        engine.start();
        plane::common::TaskInfo task;
        task.taskId = "task-cleanup-timeout";
        task.taskCode = plane::common::TaskCode::AntiUav;
        task.taskAction = plane::common::TaskAction::Start;
        task.targetTrackId = "T-01";
        std::string error;
        require(engine.start(2, task, error), "启动反无任务失败: " + error);
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        require(engine.abort(false), "中止任务失败");
        engine.stop();

        require(flight.stop_terminal_calls.load() >= 3, "超时场景下应重发 3 次 Stop");
        require(flight.clear_offboard_calls.load() == 0, "Stop 确认超时严禁调用 clear_offboard 强切 Hold");
        require(flight.discard_offboard_calls.load() == 1, "Stop 确认超时应仅清理本地 Offboard 状态");
    }

    // 3) 清理前本就为 NotStarted 且 stop_timeout_ms=4000：应走 200 ms 短窗口完成，不得阻塞 4 s
    {
        plane::core::EventBus bus;
        const auto cfg = make_engine_config(/*stop_timeout_ms=*/4000);
        FakeFlightControl flight;
        FakeStateStore states;
        FakeSystemParam sys_param;
        FakeTargetStore targets;
        FakeCameraControl camera;
        flight.terminal_status = TerminalGuidanceStatus{false, 0, TerminalGuidanceState::NotStarted, 1,
                                                        std::chrono::steady_clock::now()};

        plane::task::TaskExecutionEngine engine(bus, cfg, flight, states, sys_param, targets, camera);
        engine.start();
        plane::common::TaskInfo task;
        task.taskId = "task-cleanup-short-window";
        task.taskCode = plane::common::TaskCode::AntiUav;
        task.taskAction = plane::common::TaskAction::Start;
        task.targetTrackId = "T-01";
        std::string error;
        require(engine.start(3, task, error), "启动反无任务失败: " + error);
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        const auto t0 = std::chrono::steady_clock::now();
        require(engine.abort(false), "中止任务失败");
        const auto elapsed_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
        engine.stop();

        require(elapsed_ms < 1000, "原态已为 NotStarted 时不得阻塞 4 s，实际耗时=" + std::to_string(elapsed_ms));
        require(flight.stop_terminal_calls.load() >= 3, "短清理窗口也应发满 3 次 Stop");
        require(flight.clear_offboard_calls.load() == 1, "短清理窗口完成后应正常调用 clear_offboard");
    }

    // 4) RcSmoothTakeover 在 px4_terminal Striking 态等待，飞控平滑结束转入 Failed 后应自动补发 Stop 促其复位 NotStarted
    {
        plane::core::EventBus bus;
        const auto cfg = make_engine_config(/*stop_timeout_ms=*/2000);
        FakeFlightControl flight;
        FakeStateStore states;
        FakeSystemParam sys_param;
        FakeTargetStore targets;
        FakeCameraControl camera;
        flight.terminal_status = TerminalGuidanceStatus{true, 0x0F, TerminalGuidanceState::Striking, 1,
                                                        std::chrono::steady_clock::now()};
        flight.on_stop_terminal = [&](int attempt) {
            if (attempt == 3) {
                std::lock_guard<std::mutex> lock(flight.mutex);
                flight.terminal_status = TerminalGuidanceStatus{false, 0, TerminalGuidanceState::Failed, 1,
                                                                std::chrono::steady_clock::now()};
            } else if (attempt >= 4) {
                std::lock_guard<std::mutex> lock(flight.mutex);
                flight.terminal_status = TerminalGuidanceStatus{false, 0, TerminalGuidanceState::NotStarted, 1,
                                                                std::chrono::steady_clock::now()};
                flight.timeline.push_back("not_started");
            }
        };

        plane::task::TaskExecutionEngine engine(bus, cfg, flight, states, sys_param, targets, camera);
        engine.start();
        plane::common::TaskInfo task;
        task.taskId = "task-rc-failed-retry";
        task.taskCode = plane::common::TaskCode::AntiUav;
        task.taskAction = plane::common::TaskAction::Start;
        task.targetTrackId = "T-01";
        std::string error;
        require(engine.start(4, task, error), "启动反无任务失败: " + error);
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        require(engine.abort_with_mode(plane::task::TaskExecutionEngineApi::AbortMode::RcSmoothTakeover),
                "RcSmoothTakeover 中止任务失败");
        engine.stop();

        require(flight.stop_terminal_calls.load() >= 4, "观测到 state=Failed 后应补发 TUNNEL Stop");
        require(flight.clear_offboard_calls.load() == 1, "补发 Stop 确认 NotStarted 后应调用 clear_offboard");
    }

    // 5) px4_terminal 等待期间飞手切模式开关硬接管（can_advance=false）：按方案 A 仍等至 NotStarted（或满超时），不得提前跳过
    {
        plane::core::EventBus bus;
        const auto cfg = make_engine_config(/*stop_timeout_ms=*/600);
        FakeFlightControl flight;
        FakeStateStore states;
        FakeSystemParam sys_param;
        FakeTargetStore targets;
        FakeCameraControl camera;
        flight.terminal_status = TerminalGuidanceStatus{true, 0x0F, TerminalGuidanceState::Striking, 1,
                                                        std::chrono::steady_clock::now()};
        flight.can_advance = false;

        plane::task::TaskExecutionEngine engine(bus, cfg, flight, states, sys_param, targets, camera);
        engine.start();
        plane::common::TaskInfo task;
        task.taskId = "task-takeover-wait-full";
        task.taskCode = plane::common::TaskCode::AntiUav;
        task.taskAction = plane::common::TaskAction::Start;
        task.targetTrackId = "T-01";
        std::string error;
        require(engine.start(5, task, error), "启动反无任务失败: " + error);
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        const auto t0 = std::chrono::steady_clock::now();
        require(engine.abort_with_mode(plane::task::TaskExecutionEngineApi::AbortMode::Takeover),
                "Takeover 中止任务失败");
        const auto elapsed_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
        engine.stop();

        require(elapsed_ms >= 550,
                "px4_terminal 硬接管等待未按方案 A 等满超时（或 NotStarted）: elapsed_ms=" + std::to_string(elapsed_ms));
        require(flight.clear_offboard_calls.load() == 0 && flight.discard_offboard_calls.load() == 1,
                "px4_terminal 硬接管超时后严禁调 clear_offboard，只能 discard_offboard_state");
    }

    // 6) MidcoursePx4Terminal 启用 RC 平滑接管且当前 CH7=0(Inactive) 时，禁止触发迎头二次尾追
    {
        auto cfg = make_engine_config(/*stop_timeout_ms=*/1000);
        cfg.fc_rc_smooth_takeover_enabled = true;
        cfg.fc_rc_smooth_takeover_channel = 7;
        cfg.midcourse_reattack_following_on_failure = true;
        cfg.midcourse_enter_on_handover = true;
        FakeFlightControl flight;
        flight.rc_switch_state = plane::flight_control::RcSwitchState::Inactive;
        plane::task::SuicideTaskContext ctx;
        ctx.taskId = "task-no-reattack-on-rc0";
        ctx.targetTrackId = "T-01";
        ctx.activeHandoverSignal = plane::core::MidcourseHandoverSignal::HandoverReady;
        ctx.attackAttempt = 1;

        auto node_cfg = make_config();
        int prepare_calls = 0;
        std::vector<int> midcourse_attempts;
        plane::task::AntiUavInterceptNode intercept(
            "AntiUavIntercept", node_cfg, &flight, &cfg, &ctx, [&](std::string&) {
                ++prepare_calls;
                return true;
            });
        ScriptedActionNode midcourse("Midcourse", node_cfg, &ctx, {{BT::NodeStatus::SUCCESS, {}, false}}, nullptr,
                                     &midcourse_attempts);
        ScriptedActionNode terminal("TerminalGuidance", node_cfg, &ctx,
                                    {{BT::NodeStatus::FAILURE, "飞控上报 Failed", true}});
        intercept.addChild(&midcourse);
        intercept.addChild(&terminal);

        require(intercept.executeTick() == BT::NodeStatus::FAILURE, "CH7=0 时失败应直接退出，不得二次尾追");
        require(prepare_calls == 0 && midcourse_attempts.size() == 1 && ctx.attackAttempt == 1,
                "CH7=0 时不得调用回合间重攻清理或重入中制导");
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        test_intercept_node_headon_fail_then_following_reattack();
        test_intercept_node_non_retryable_and_midcourse_failure();
        test_onboard_terminal_reattack_keeps_offboard_alive();
        test_px4_terminal_cleanup_order_and_timeout();
        if (argc > 1 && argv[1][0] != '\0') {
            test_e2e_reattack_keeps_offboard_alive(argv[1]);
        }
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
    return 0;
}

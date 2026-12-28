#include <spdlog/spdlog.h>

#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "camera/camera_control_api.h"
#include "communication/communication_events.h"
#include "core/config.h"
#include "core/event_bus.h"
#include "core/system_param_api.h"
#include "flight_control/flight_control_api.h"
#include "geo/geo_tool.h"
#include "state/state_store_api.h"
#include "target/target_store.h"
#include "task/command_tree_plan.h"
#include "task/nodes/e2e_controller.h"
#include "task/task_events.h"
#include "task/task_execution_engine.h"

namespace {

using Clock = std::chrono::steady_clock;

void require(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "断言失败: %s\n", message);
        std::exit(1);
    }
}

class FakeFlightControl final : public plane::flight_control::FlightControlApi {
   public:
    explicit FakeFlightControl(bool start_streaming = true) {
        if (start_streaming) {
            motion.receive_time_s = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
            telemetry_streaming.store(true, std::memory_order_release);
        }
        telemetry_thread = std::thread([this]() {
            while (!stop_thread.load(std::memory_order_acquire)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                if (!telemetry_streaming.load(std::memory_order_acquire)) {
                    continue;
                }
                std::function<void(const plane::flight_control::OwnMotionState&)> cb;
                plane::flight_control::OwnMotionState copy;
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    if (!motion.connected) {
                        continue;
                    }
                    motion.receive_time_s = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
                    copy = motion;
                    cb = listener;
                }
                if (cb) {
                    cb(copy);
                }
            }
        });
    }

    ~FakeFlightControl() override {
        stop_thread.store(true, std::memory_order_release);
        if (telemetry_thread.joinable()) {
            telemetry_thread.join();
        }
    }

    bool control_can_advance() const override { return can_advance.load(std::memory_order_acquire); }
    void cancel_execution(std::uint64_t execution_id) override {
        canceled_execution_id.store(execution_id, std::memory_order_release);
        ++cancel_execution_calls;
    }
    bool arm(std::string&) override { return true; }
    bool disarm(std::string&) override { return true; }
    bool takeoff(float, std::string&) override { return true; }
    bool land(std::string&) override { return true; }
    bool return_to_launch(std::string&) override { return true; }
    bool hold(std::string&) override {
        ++hold_calls;
        return true;
    }
    bool stop_motor(std::string&) override { return true; }
    bool goto_waypoint(const plane::common::GeoPoint&, std::string&) override { return true; }
    bool execute_route(const std::vector<plane::common::GeoPoint>&, std::string&) override { return true; }
    bool set_ned_velocity(const plane::common::NedVelocity&, std::string&) override {
        ++velocity_calls;
        return true;
    }
    bool set_ned_velocity_acceleration(const plane::common::VelocityCommand&, double, std::string&) override {
        return true;
    }
    bool set_attitude(const plane::flight_control::AttitudeSetpoint&, std::string&) override { return true; }
    bool set_body_rate_thrust(const plane::flight_control::BodyRateThrustSetpoint& setpoint,
                              std::string& error) override {
        if (!can_advance.load(std::memory_order_acquire)) {
            error = "当前执行因飞控模式切换已中止";
            return false;
        }
        std::lock_guard<std::mutex> lock(mutex);
        if (fail_body_rate_thrust) {
            error = "模拟角速率下发失败";
            return false;
        }
        body_rate_setpoints.push_back(setpoint);
        return true;
    }
    bool get_cached_flight_control_params(plane::flight_control::FlightControlParams&, std::string&) const override {
        return false;
    }
    bool start_terminal_guidance(std::uint64_t, std::string&) override {
        ++start_terminal_guidance_calls;
        return true;
    }
    bool stop_terminal_guidance(std::string&) override {
        ++stop_terminal_guidance_calls;
        return true;
    }
    void release_offboard_setpoints() override { ++release_offboard_calls; }
    void clear_offboard() override { ++clear_offboard_calls; }

    std::string link_state() const override { return "connected"; }

    plane::flight_control::FlightStatus flight_status() const override {
        std::lock_guard<std::mutex> lock(mutex);
        plane::flight_control::FlightStatus status;
        status.connected = motion.connected;
        status.armed = true;
        status.in_air = motion.in_air;
        status.landed_in_air = motion.in_air;
        status.flight_mode = "Offboard";
        return status;
    }

    plane::common::VehicleState own_state() const override {
        std::lock_guard<std::mutex> lock(mutex);
        plane::common::VehicleState state;
        state.planeId = "uav1";
        state.geoPos = motion.geoPos;
        state.startPos = plane::common::GeoPoint{motion.geoPos.latitude, motion.geoPos.longitude, 0.0F, 0.0F};
        state.vn_m_s = static_cast<float>(motion.vn_m_s);
        state.ve_m_s = static_cast<float>(motion.ve_m_s);
        state.vd_m_s = static_cast<float>(motion.vd_m_s);
        state.roll_deg = static_cast<float>(motion.roll_deg);
        state.pitch_deg = static_cast<float>(motion.pitch_deg);
        state.yaw_deg = static_cast<float>(motion.yaw_deg);
        state.inair = motion.in_air;
        return state;
    }

    plane::flight_control::OwnMotionState own_motion_state() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return motion;
    }

    void set_telemetry_streaming(bool enabled) {
        telemetry_streaming.store(enabled, std::memory_order_release);
    }

    void set_motion_state_listener(std::function<void(const plane::flight_control::OwnMotionState&)> cb) override {
        std::lock_guard<std::mutex> lock(mutex);
        listener = std::move(cb);
    }

    void set_own_geo(double lat, double lon, float height, float alt) {
        std::function<void(const plane::flight_control::OwnMotionState&)> cb;
        plane::flight_control::OwnMotionState copy;
        {
            std::lock_guard<std::mutex> lock(mutex);
            motion.geoPos = plane::common::GeoPoint{lat, lon, height, alt};
            motion.receive_time_s = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
            copy = motion;
            cb = listener;
        }
        if (cb) {
            cb(copy);
        }
    }

    std::size_t body_rate_count() const {
        std::lock_guard<std::mutex> lock(mutex);
        return body_rate_setpoints.size();
    }

    mutable std::mutex mutex;
    plane::flight_control::OwnMotionState motion{
        /*connected=*/true,
        /*in_air=*/true,
        /*position_valid=*/true,
        plane::common::GeoPoint{30.0, 120.0, 40.0F, 40.0F},
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        /*body_rate_valid=*/true,
        0.0,
    };
    bool fail_body_rate_thrust = false;
    std::vector<plane::flight_control::BodyRateThrustSetpoint> body_rate_setpoints;
    std::function<void(const plane::flight_control::OwnMotionState&)> listener;
    std::atomic<bool> can_advance{true};
    std::atomic<std::uint64_t> canceled_execution_id{0};
    std::atomic<int> cancel_execution_calls{0};
    std::atomic<int> velocity_calls{0};
    std::atomic<int> release_offboard_calls{0};
    std::atomic<int> clear_offboard_calls{0};
    std::atomic<int> hold_calls{0};
    std::atomic<int> start_terminal_guidance_calls{0};
    std::atomic<int> stop_terminal_guidance_calls{0};
    std::atomic<bool> telemetry_streaming{false};
    std::atomic<bool> stop_thread{false};
    std::thread telemetry_thread;
};

class FakeStateStore final : public plane::state::StateStoreApi {
   public:
    explicit FakeStateStore(FakeFlightControl& fc) : fc_(fc) {}
    plane::common::VehicleState own_state() const override { return fc_.own_state(); }
    std::vector<plane::common::VehicleState> peer_states() const override { return {}; }
    bool peer_state(const std::string&, plane::common::VehicleState&) const override { return false; }
    plane::state::GcsLinkState gcs_link() const override { return {true}; }
    void update_own_state(const plane::common::VehicleState&) override {}
    void update_peer_state(const plane::common::VehicleState&) override {}
    void set_gcs_link_connected(bool) override {}

   private:
    FakeFlightControl& fc_;
};

class FakeSystemParam final : public plane::core::SystemParamApi {
   public:
    plane::common::SystemParam current() const override { return {20.0}; }
};

class FakeCameraControl final : public plane::camera::CameraControlApi {
   public:
    void submit_command(const plane::common::PodCommand&, std::chrono::steady_clock::time_point) override {}
    void set_task_auto_lock_enabled(bool enabled) override {
        std::lock_guard<std::mutex> lock(mutex);
        auto_lock_history.push_back(enabled);
    }
    std::optional<plane::common::PodState> pod_state() const override { return std::nullopt; }
    std::optional<plane::camera::PodGimbalState> gimbal_state() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return optical.gimbal;
    }
    plane::camera::PodOpticalState optical_state() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return optical;
    }
    bool tracking_valid() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return optical.connected && optical.tracking_valid;
    }
    void begin_task_gimbal_control() override {
        std::lock_guard<std::mutex> lock(mutex);
        ++begin_gimbal_calls;
        task_gimbal_active = true;
    }
    bool set_task_gimbal_angles(std::optional<plane::camera::TaskGimbalAngles> angles) override {
        std::lock_guard<std::mutex> lock(mutex);
        if (!task_gimbal_active || simulate_manual_override) return false;
        if (angles) {
            gimbal_angle_history.push_back(*angles);
        } else {
            ++clear_gimbal_calls;
        }
        return true;
    }
    void end_task_gimbal_control() override {
        std::lock_guard<std::mutex> lock(mutex);
        ++end_gimbal_calls;
        task_gimbal_active = false;
    }

    void push_optical_frame(bool tracking, double yaw_mis_deg = 0.0, double pitch_mis_deg = 0.0) {
        std::lock_guard<std::mutex> lock(mutex);
        optical.connected = true;
        optical.tracking_valid = tracking;
        optical.yaw_misalignment_deg = yaw_mis_deg;
        optical.pitch_misalignment_deg = pitch_mis_deg;
        optical.gimbal = plane::camera::PodGimbalState{0.0, -52.0, 0.0, 0.0, 1000, std::nullopt, std::nullopt};
        optical.sample_monotonic_s = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
        ++optical.frame_sequence;
    }

    mutable std::mutex mutex;
    plane::camera::PodOpticalState optical;
    std::vector<bool> auto_lock_history;
    std::vector<plane::camera::TaskGimbalAngles> gimbal_angle_history;
    int begin_gimbal_calls = 0;
    int end_gimbal_calls = 0;
    int clear_gimbal_calls = 0;
    bool task_gimbal_active = false;
    bool simulate_manual_override = false;
};

plane::common::GeoPoint offset_north_m(const plane::common::GeoPoint& origin, double north_m, float alt_m) {
    // 纬度 1 度约 111195 米，用于构造测试目标水平距离。
    return plane::common::GeoPoint{origin.latitude + north_m / 111195.0, origin.longitude, alt_m, alt_m};
}

std::string resolve_existing_file(const std::vector<const char*>& candidates) {
    for (const char* candidate : candidates) {
        if (std::filesystem::exists(candidate)) {
            return candidate;
        }
    }
    return {};
}

std::string resolve_e2e_config_path(int argc, char** argv) {
    if (argc > 1 && std::filesystem::exists(argv[1])) {
        return argv[1];
    }
    const std::string found =
        resolve_existing_file({"config/e2e/config/e2e.ini", "../algorithm/e2e_alg/config/e2e.ini"});
    return found.empty() ? "config/e2e/config/e2e.ini" : found;
}

std::string trim_ini_text(const std::string& input) {
    std::size_t begin = 0;
    while (begin < input.size() && std::isspace(static_cast<unsigned char>(input[begin]))) ++begin;
    std::size_t end = input.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(input[end - 1]))) --end;
    return input.substr(begin, end - begin);
}

std::string extract_e2e_ini_field(const std::string& ini_path, const std::string& field_name) {
    std::ifstream in(ini_path);
    require(in.is_open(), "无法读取 E2E INI 文件");
    std::string section;
    std::string line;
    int line_no = 0;
    while (std::getline(in, line)) {
        ++line_no;
        if (line_no == 1 && line.size() >= 3 && static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB && static_cast<unsigned char>(line[2]) == 0xBF) {
            line.erase(0, 3);
        }
        line = trim_ini_text(line);
        if (line.empty() || line[0] == '#' || line[0] == ';') continue;
        if (line[0] == '[') {
            const std::size_t close = line.find(']');
            if (close != std::string::npos) {
                section = trim_ini_text(line.substr(1, close - 1));
            }
            continue;
        }
        if (section != "e2e") continue;
        const std::size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        if (trim_ini_text(line.substr(0, eq)) == field_name) {
            std::string val = line.substr(eq + 1);
            for (std::size_t i = 0; i < val.size(); ++i) {
                if (val[i] == '#' || val[i] == ';') {
                    val.resize(i);
                    break;
                }
            }
            return trim_ini_text(val);
        }
    }
    return {};
}

std::string write_e2e_manifest_for_seeker(const std::string& base_e2e_ini, const std::string& seeker_ini_path,
                                          const std::filesystem::path& out_path) {
    const auto base_dir = std::filesystem::weakly_canonical(base_e2e_ini).parent_path();
    const std::string policy_rel = extract_e2e_ini_field(base_e2e_ini, "policy");
    const std::string aircraft_rel = extract_e2e_ini_field(base_e2e_ini, "aircraft");
    const std::string safety_rel = extract_e2e_ini_field(base_e2e_ini, "safety");
    require(!policy_rel.empty() && !aircraft_rel.empty() && !safety_rel.empty(),
            "基础 e2e.ini 缺少 policy/aircraft/safety 字段");
    const auto resolve_module = [&](const std::string& spec) {
        const std::filesystem::path p(spec);
        return std::filesystem::weakly_canonical(p.is_absolute() ? p : (base_dir / p)).string();
    };
    const std::string abs_seeker = std::filesystem::weakly_canonical(seeker_ini_path).string();
    std::ofstream out(out_path);
    require(out.is_open(), "无法写入测试用 E2E 装配 INI");
    out << "[e2e]\n"
        << "name = e2e_unit_test_override\n"
        << "policy = " << resolve_module(policy_rel) << "\n"
        << "aircraft = " << resolve_module(aircraft_rel) << "\n"
        << "seeker = " << abs_seeker << "\n"
        << "safety = " << resolve_module(safety_rel) << "\n"
        << "active_ramp_s = 0.40\n";
    out.close();
    return out_path.string();
}

bool wait_until(const std::function<bool()>& predicate, std::chrono::milliseconds timeout) {
    const auto deadline = Clock::now() + timeout;
    while (Clock::now() < deadline) {
        if (predicate()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return predicate();
}

plane::core::AppConfig make_base_config(const std::string& e2e_config_file, const std::string& log_dir) {
    plane::core::AppConfig config;
    config.plane_id = "uav1";
    config.pod_model = "aisheng-d75";
    config.log_dir = log_dir;
    config.bt_update_rate_hz = 20;
    config.midcourse_target_history_size = 20;
    config.midcourse_target_timeout_ms = 5000;
    config.anti_uav_guidance_mode = plane::core::AntiUavGuidanceMode::E2e;
    config.e2e_config_file = e2e_config_file;
    config.e2e_auto_track_distance_m = 200.0;
    config.e2e_timeout_ms = 300000;
    config.e2e_warmup_duration_ms = 80;
    config.e2e_v_max_m_s = 35.0;
    config.e2e_gaze_assist_enable = true;
    config.e2e_caged_pitch_deg = -52.0;
    return config;
}

void test_command_tree_plan() {
    plane::flight_control::FlightStatus in_air;
    in_air.in_air = true;
    in_air.armed = true;
    const auto mid_nodes =
        plane::task::anti_uav_node_names(in_air, plane::core::AntiUavGuidanceMode::MidcoursePx4Terminal);
    require(mid_nodes == std::vector<std::string>({"WaitTarget", "Midcourse", "TerminalGuidance"}),
            "MidcoursePx4Terminal 分支节点序列错误");

    const auto mid_e2e_nodes =
        plane::task::anti_uav_node_names(in_air, plane::core::AntiUavGuidanceMode::MidcourseE2e);
    require(mid_e2e_nodes == std::vector<std::string>({"WaitTarget", "Midcourse", "E2e"}),
            "MidcourseE2e 在空分支节点序列错误");

    const auto e2e_nodes = plane::task::anti_uav_node_names(in_air, plane::core::AntiUavGuidanceMode::E2e);
    require(e2e_nodes == std::vector<std::string>({"WaitTarget", "E2e"}), "E2e 在空分支节点序列错误");

    plane::flight_control::FlightStatus on_ground;
    on_ground.in_air = false;
    on_ground.armed = false;
    const auto mid_e2e_ground_nodes =
        plane::task::anti_uav_node_names(on_ground, plane::core::AntiUavGuidanceMode::MidcourseE2e);
    require(mid_e2e_ground_nodes == std::vector<std::string>({"Arm", "Takeoff", "WaitTarget", "Midcourse", "E2e"}),
            "MidcourseE2e 地面分支节点序列错误");

    const auto e2e_ground_nodes =
        plane::task::anti_uav_node_names(on_ground, plane::core::AntiUavGuidanceMode::E2e);
    require(e2e_ground_nodes == std::vector<std::string>({"Arm", "Takeoff", "WaitTarget", "E2e"}),
            "E2e 地面分支节点序列错误");
}

void test_seeker_mismatch_rejected(const std::string& aisheng_e2e_config, const std::string& packaged_e2e_config,
                                   const std::string& log_dir) {
    {
        plane::core::AppConfig config = make_base_config(aisheng_e2e_config, log_dir);
        config.pod_model = "jielian_a2416a";
        plane::core::EventBus bus;
        FakeFlightControl fc;
        FakeStateStore state_store(fc);
        plane::target::TargetStore target_store(bus, config);
        target_store.start();
        FakeCameraControl camera;
        plane::task::E2eController controller(config, fc, state_store, target_store, camera);

        std::string error;
        const bool started = controller.begin("T1", 0, error);
        require(!started && error.find("导引头型号") != std::string::npos,
                "两轴 E2E 配置与捷联 pod_model 不一致时未拒绝启动");
        target_store.stop();
    }
    const std::string packaged_seeker = extract_e2e_ini_field(packaged_e2e_config, "seeker");
    if (!packaged_seeker.empty()) {
        plane::core::AppConfig config = make_base_config(packaged_e2e_config, log_dir);
        config.pod_model = (packaged_seeker == "aisheng-d75") ? "jielian_a2416a" : "aisheng-d75";
        plane::core::EventBus bus;
        FakeFlightControl fc;
        FakeStateStore state_store(fc);
        plane::target::TargetStore target_store(bus, config);
        target_store.start();
        FakeCameraControl camera;
        plane::task::E2eController controller(config, fc, state_store, target_store, camera);

        std::string error;
        const bool started = controller.begin("T1", 0, error);
        require(!started && error.find("导引头型号") != std::string::npos,
                "随包 e2e.ini 与本机 pod_model 不一致时未拒绝启动");
        target_store.stop();
    }
}

void test_strapdown_e2e_configs_load_and_step(const std::string& packaged_e2e_config, const std::string& log_dir) {
    const auto cfg_dir = std::filesystem::weakly_canonical(packaged_e2e_config).parent_path();
    const std::filesystem::path real_6s_config = cfg_dir / "e2e_real_6s.ini";
    require(std::filesystem::exists(real_6s_config), "未找到随包 6S 真机 E2E 配置文件 e2e_real_6s.ini");

    auto verify_strapdown_bundle = [&](const std::string& config_path, const char* case_name) {
        const auto case_log_dir = std::filesystem::path(log_dir) / case_name;
        std::filesystem::create_directories(case_log_dir);
        plane::core::AppConfig config = make_base_config(config_path, case_log_dir.string());
        config.pod_model = "jielian_a2416a";
        config.e2e_warmup_duration_ms = 50;
        config.e2e_v_max_m_s = 30.0;

        plane::core::EventBus bus;
        FakeFlightControl fc(/*start_streaming=*/true);
        FakeStateStore state_store(fc);
        plane::target::TargetStore target_store(bus, config);
        target_store.start();
        plane::common::GcsTarget target;
        target.trackId = "T-SD";
        target.timestamp_ms = 60000;
        target.geoPos = offset_north_m(fc.motion.geoPos, 180.0, 50.0F);
        bus.publish(plane::communication::events::kGcsTargetReceived, target);

        FakeCameraControl camera;
        camera.push_optical_frame(/*tracking=*/false);
        plane::task::E2eController controller(config, fc, state_store, target_store, camera);
        std::string error;
        require(controller.begin("T-SD", 0, error), "捷联 E2E 配置文件启动失败");
        require(wait_until([&]() { return fc.body_rate_count() >= 3; }, std::chrono::milliseconds(400)),
                "捷联 E2E 配置文件未在预热后切入 Active 下发 BodyRateThrust");
        {
            std::lock_guard<std::mutex> lock(camera.mutex);
            require(camera.begin_gimbal_calls == 0 && camera.gimbal_angle_history.empty(),
                    "捷联导引头不应开启两轴任务云台角度控制");
        }
        controller.stop();
        target_store.stop();
    };

    if (extract_e2e_ini_field(packaged_e2e_config, "seeker") == "jielian_a2416a") {
        verify_strapdown_bundle(packaged_e2e_config, "strapdown_sitl_default");
    }
    verify_strapdown_bundle(real_6s_config.string(), "strapdown_real_6s");
}

void test_e2e_auto_track_gaze_handover_and_timeout(const std::string& e2e_config_file, const std::string& log_dir) {
    // 1) 验证水平距离 >= 200m 不触发，进入 < 200m 触发一次自动跟踪，距离拉大不取消，光学锁定后预锁凝视交权，
    //    并且支持 TaskInfo.targetHistory 零等待 1 帧启动与 timeout_ms 超时失败清理。
    plane::core::AppConfig config = make_base_config(e2e_config_file, log_dir);
    config.e2e_auto_track_distance_m = 200.0;
    config.e2e_warmup_duration_ms = 60;
    config.e2e_timeout_ms = 550;
    // 故意设极小的末端专用阈值，验证全程 e2e 不受 terminal_timeout_ms 与 optical_loss_timeout_ms 误截断
    config.e2e_terminal_timeout_ms = 80;
    config.e2e_optical_loss_timeout_ms = 50;

    plane::core::EventBus bus;
    FakeFlightControl fc;
    FakeStateStore state_store(fc);
    FakeSystemParam system_param;
    plane::target::TargetStore target_store(bus, config);
    target_store.start();
    FakeCameraControl camera;
    camera.push_optical_frame(/*tracking=*/false);

    plane::task::TaskExecutionEngine engine(bus, config, fc, state_store, system_param, target_store, camera);
    engine.init();
    engine.start();

    std::mutex result_mutex;
    std::optional<plane::task::TaskEngineResult> finished_result;
    std::vector<std::string> progress_nodes;
    bus.subscribe<plane::task::TaskProgress>(plane::task::events::kExecutionProgress,
                                             [&](const plane::task::TaskProgress& progress) {
                                                 std::lock_guard<std::mutex> lock(result_mutex);
                                                 progress_nodes.push_back(progress.currentNode);
                                             });
    bus.subscribe<plane::task::TaskEngineResult>(plane::task::events::kEngineResult,
                                                 [&](const plane::task::TaskEngineResult& result) {
                                                     std::lock_guard<std::mutex> lock(result_mutex);
                                                     finished_result = result;
                                                 });

    // 通过 TaskInfo.targetHistory 预置 1 帧位于 260m 处的目标（> 200m，不触发自动跟踪）
    plane::common::TaskInfo task;
    task.taskId = "e2e-task-1";
    task.taskCode = plane::common::TaskCode::AntiUav;
    task.targetTrackId = "T1";
    task.taskAction = plane::common::TaskAction::Start;
    plane::common::GcsTarget far_target;
    far_target.trackId = "T1";
    far_target.timestamp_ms = 10000;
    far_target.geoPos = offset_north_m(fc.motion.geoPos, 260.0, 50.0F);
    require(plane::geo::GeoCalculator::distance_m(fc.motion.geoPos, far_target.geoPos) > 200.0,
            "远距测试点应大于 200m");
    task.targetHistory.push_back(far_target);

    std::string error;
    require(engine.start(1, task, error), "启动 E2E AntiUav 任务失败");

    // 应很快完成 Warmup 并输出 BodyRateThrust，且此时距离 260m 尚未触发自动锁定
    require(wait_until([&]() { return fc.body_rate_count() >= 3; }, std::chrono::milliseconds(300)),
            "E2E 未在预热后切入 Active 下发 BodyRateThrust");
    {
        std::lock_guard<std::mutex> lock(camera.mutex);
        require(camera.auto_lock_history.empty(), "水平距离 260m (>= 200m) 时不应触发自动跟踪");
        require(camera.begin_gimbal_calls == 1 && !camera.gimbal_angle_history.empty(),
                "双轴 D75 未启动任务云台待命/预锁凝视角度引导");
    }

    // 目标逼近到 170m (< 200m)，应立即触发一次自动锁定
    plane::common::GcsTarget near_target;
    near_target.trackId = "T1";
    near_target.timestamp_ms = 10500;
    near_target.geoPos = offset_north_m(fc.motion.geoPos, 170.0, 50.0F);
    require(plane::geo::GeoCalculator::distance_m(fc.motion.geoPos, near_target.geoPos) < 200.0,
            "近距测试点应小于 200m");
    bus.publish(plane::communication::events::kGcsTargetReceived, near_target);

    require(wait_until(
                [&]() {
                    std::lock_guard<std::mutex> lock(camera.mutex);
                    return camera.auto_lock_history.size() == 1 && camera.auto_lock_history.front();
                },
                std::chrono::milliseconds(200)),
            "水平距离小于 200m 后未触发自动跟踪");

    // 目标再次拉远到 280m，不应取消已开启的自动跟踪
    plane::common::GcsTarget far_again;
    far_again.trackId = "T1";
    far_again.timestamp_ms = 11000;
    far_again.geoPos = offset_north_m(fc.motion.geoPos, 280.0, 50.0F);
    bus.publish(plane::communication::events::kGcsTargetReceived, far_again);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    {
        std::lock_guard<std::mutex> lock(camera.mutex);
        require(camera.auto_lock_history.size() == 1 && camera.auto_lock_history.front(),
                "距离重新大于等于 200m 时不应取消自动跟踪");
    }

    // 导引头进入真实光学跟踪（tracking_valid = true），应立即暂停下发角度并清空待发队列（可逆让权，不关闭通道）
    camera.push_optical_frame(/*tracking=*/true, 0.5, -0.3);
    require(wait_until(
                [&]() {
                    std::lock_guard<std::mutex> lock(camera.mutex);
                    return camera.clear_gimbal_calls >= 1;
                },
                std::chrono::milliseconds(200)),
            "导引头进入 tracking_valid 后 E2E 未暂停任务云台角度下发并清空待发队列");
    std::size_t angles_at_lock = 0;
    {
        std::lock_guard<std::mutex> lock(camera.mutex);
        require(camera.task_gimbal_active && camera.end_gimbal_calls == 0,
                "光学锁定期间应保持可逆让权，不永久关闭任务云台通道");
        angles_at_lock = camera.gimbal_angle_history.size();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    {
        std::lock_guard<std::mutex> lock(camera.mutex);
        require(camera.gimbal_angle_history.size() == angles_at_lock,
                "光学锁定期间 E2E 不得继续下发任务云台角度");
    }

    // 中途光学失锁超过 state_timeout_s（0.10 s），应自动恢复凝视角度引导重捕目标
    camera.push_optical_frame(/*tracking=*/false);
    require(wait_until(
                [&]() {
                    std::lock_guard<std::mutex> lock(camera.mutex);
                    return camera.gimbal_angle_history.size() > angles_at_lock;
                },
                std::chrono::milliseconds(300)),
            "光学失锁确认后 E2E 未自动恢复凝视角度引导重捕目标");

    // 模拟人工机械接管，应立即永久释放任务云台通道
    {
        std::lock_guard<std::mutex> lock(camera.mutex);
        camera.simulate_manual_override = true;
    }
    require(wait_until(
                [&]() {
                    std::lock_guard<std::mutex> lock(camera.mutex);
                    return !camera.task_gimbal_active && camera.end_gimbal_calls >= 1;
                },
                std::chrono::milliseconds(200)),
            "人工机械接管后 E2E 未永久释放任务云台控制通道");

    // 等待 e2e_timeout_ms 到期，验证超时失败、切 Hold 清理、UnlockTarget 以及不发末制导 TUNNEL Stop
    require(wait_until(
                [&]() {
                    std::lock_guard<std::mutex> lock(result_mutex);
                    return finished_result.has_value();
                },
                std::chrono::milliseconds(1500)),
            "E2E 未按 timeout_ms 超时结束任务");
    {
        std::lock_guard<std::mutex> lock(result_mutex);
        require(finished_result->status == plane::common::TaskStatus::Failed, "E2E 超时终态应为 Failed");
        require(finished_result->detail.find("超时") != std::string::npos, "E2E 超时失败详情缺少超时说明");
        require(finished_result->currentNode == "E2e", "E2E 超时上报 currentNode 应为 E2e");
    }
    require(fc.clear_offboard_calls.load() >= 1, "E2E 超时退出未停止 Offboard 切回 Hold");
    require(fc.stop_terminal_guidance_calls.load() == 0, "E2E 分支退出不应发送末制导 TUNNEL Stop");
    {
        std::lock_guard<std::mutex> lock(camera.mutex);
        require(camera.auto_lock_history.size() == 2 && camera.auto_lock_history[0] && !camera.auto_lock_history[1],
                "E2E 任务退出清理未触发 UnlockTarget 关闭自动锁定");
    }

    // 验证 .e2elog 黑匣子已落盘且非空
    bool found_e2elog = false;
    const auto e2e_log_path = std::filesystem::path(log_dir) / "e2e";
    if (std::filesystem::exists(e2e_log_path)) {
        for (const auto& entry : std::filesystem::directory_iterator(e2e_log_path)) {
            if (entry.path().extension() == ".e2elog" && entry.file_size() > 0) {
                found_e2elog = true;
                break;
            }
        }
    }
    require(found_e2elog, "E2E 会话结束后未发现有效 .e2elog 黑匣子文件");

    engine.stop();
    target_store.stop();
}

void test_invalid_receive_time_and_telemetry_timeout(const std::string& e2e_config_file, const std::string& log_dir) {
    // 1) 未收到真实运动遥测时标（receive_time_s == 0.0）时，禁止用当前时间伪造，begin() 必须拒绝启动
    {
        plane::core::AppConfig config = make_base_config(e2e_config_file, log_dir);
        plane::core::EventBus bus;
        FakeFlightControl fc(/*start_streaming=*/false);
        FakeStateStore state_store(fc);
        plane::target::TargetStore target_store(bus, config);
        target_store.start();

        plane::common::GcsTarget target;
        target.trackId = "T1";
        target.timestamp_ms = 20000;
        target.geoPos = offset_north_m(fc.motion.geoPos, 250.0, 50.0F);
        bus.publish(plane::communication::events::kGcsTargetReceived, target);

        FakeCameraControl camera;
        plane::task::E2eController controller(config, fc, state_store, target_store, camera);
        std::string error;
        const bool started = controller.begin("T1", 0, error);
        require(!started && error.find("本机状态数值非法") != std::string::npos,
                "receive_time_s 无效时 E2eController::begin 应拒绝启动");
        target_store.stop();
    }

    // 2) 运行期仅由飞控异步回调单源推入 OwnState；停止异步遥测推送超过 own_telemetry_timeout_s（0.5 s）后，
    //    control_loop 不得从缓存重复推入旧样本掩盖断流，必须触发安全回退切回 Hold。
    {
        plane::core::AppConfig config = make_base_config(e2e_config_file, log_dir);
        config.e2e_warmup_duration_ms = 60;
        config.e2e_timeout_ms = 5000;

        plane::core::EventBus bus;
        FakeFlightControl fc(/*start_streaming=*/true);
        FakeStateStore state_store(fc);
        FakeSystemParam system_param;
        plane::target::TargetStore target_store(bus, config);
        target_store.start();
        FakeCameraControl camera;
        camera.push_optical_frame(/*tracking=*/false);

        plane::task::TaskExecutionEngine engine(bus, config, fc, state_store, system_param, target_store, camera);
        engine.init();
        engine.start();

        std::mutex result_mutex;
        std::optional<plane::task::TaskEngineResult> finished_result;
        bus.subscribe<plane::task::TaskEngineResult>(plane::task::events::kEngineResult,
                                                     [&](const plane::task::TaskEngineResult& result) {
                                                         std::lock_guard<std::mutex> lock(result_mutex);
                                                         finished_result = result;
                                                     });

        plane::common::TaskInfo task;
        task.taskId = "e2e-task-telemetry-loss";
        task.taskCode = plane::common::TaskCode::AntiUav;
        task.targetTrackId = "T2";
        task.taskAction = plane::common::TaskAction::Start;
        plane::common::GcsTarget far_target;
        far_target.trackId = "T2";
        far_target.timestamp_ms = 30000;
        far_target.geoPos = offset_north_m(fc.motion.geoPos, 260.0, 50.0F);
        task.targetHistory.push_back(far_target);

        std::string error;
        require(engine.start(2, task, error), "启动遥测断流验证任务失败");
        require(wait_until([&]() { return fc.body_rate_count() >= 3; }, std::chrono::milliseconds(300)),
                "遥测断流验证任务未进入 Active");

        // 停止异步遥测推送，模拟飞控运动包断流（own_motion_state 缓存仍保留旧包且 connected=true）
        fc.set_telemetry_streaming(false);
        require(wait_until(
                    [&]() {
                        std::lock_guard<std::mutex> lock(result_mutex);
                        return finished_result.has_value();
                    },
                    std::chrono::milliseconds(1500)),
                "飞控运动遥测断流后 E2E 未按 own_telemetry_timeout_s 触发安全回退");
        {
            std::lock_guard<std::mutex> lock(result_mutex);
            require(finished_result->status == plane::common::TaskStatus::Failed,
                    "飞控运动遥测断流终态应为 Failed");
            require(finished_result->detail.find("安全回退") != std::string::npos,
                    "飞控运动遥测断流失败原因应为安全回退而非任务总超时");
        }
        require(fc.clear_offboard_calls.load() >= 1, "飞控运动遥测断流回退未停止 Offboard 切回 Hold");

        engine.stop();
        target_store.stop();
    }
}

void test_midcourse_e2e_prewarm_and_handover(const std::string& e2e_config_file, const std::string& log_dir) {
    const std::string midcourse_ini = resolve_existing_file(
        {"lib/midcourse_algorithm.ini",
         "../algorithm/midcourse_alg/config/midcourse_algorithm.ini"});
    const std::string seeker_ini = resolve_existing_file(
        {"config/seekers/aisheng-d75.ini",
         "../common/config/seekers/aisheng-d75.ini"});
    require(!midcourse_ini.empty() && !seeker_ini.empty(), "缺少 midcourse_algorithm.ini 或 aisheng-d75.ini 测试资产");

    plane::core::AppConfig config = make_base_config(e2e_config_file, log_dir);
    config.anti_uav_guidance_mode = plane::core::AntiUavGuidanceMode::MidcourseE2e;
    config.midcourse_handover_signal = plane::core::MidcourseHandoverSignal::Following;
    config.midcourse_config_file = midcourse_ini;
    config.seeker_config_file = seeker_ini;
    config.e2e_warmup_duration_ms = 120;
    config.e2e_timeout_ms = 300000;
    config.e2e_terminal_timeout_ms = 900;
    config.e2e_optical_loss_timeout_ms = 500;

    plane::core::EventBus bus;
    FakeFlightControl fc(/*start_streaming=*/true);
    fc.motion.geoPos = plane::common::GeoPoint{30.0, 120.0, 50.0F, 50.0F};
    FakeStateStore state_store(fc);
    FakeSystemParam system_param;
    plane::target::TargetStore target_store(bus, config);
    target_store.start();
    FakeCameraControl camera;
    camera.push_optical_frame(/*tracking=*/false);

    plane::task::TaskExecutionEngine engine(bus, config, fc, state_store, system_param, target_store, camera);
    engine.init();
    engine.start();

    std::mutex result_mutex;
    std::optional<plane::task::TaskEngineResult> finished_result;
    std::vector<std::string> progress_nodes;
    bus.subscribe<plane::task::TaskProgress>(plane::task::events::kExecutionProgress,
                                             [&](const plane::task::TaskProgress& progress) {
                                                 std::lock_guard<std::mutex> lock(result_mutex);
                                                 progress_nodes.push_back(progress.currentNode);
                                             });
    bus.subscribe<plane::task::TaskEngineResult>(plane::task::events::kEngineResult,
                                                 [&](const plane::task::TaskEngineResult& result) {
                                                     std::lock_guard<std::mutex> lock(result_mutex);
                                                     finished_result = result;
                                                 });

    // 预置 20 帧位于本机正上方偏北 5 m、高度 75 m 的靶机历史，使顶装两轴中制导立即进入 following 段
    plane::common::TaskInfo task;
    task.taskId = "midcourse-e2e-task-1";
    task.taskCode = plane::common::TaskCode::AntiUav;
    task.targetTrackId = "T3";
    task.taskAction = plane::common::TaskAction::Start;
    for (int i = 0; i < 20; ++i) {
        plane::common::GcsTarget frame;
        frame.trackId = "T3";
        frame.timestamp_ms = 100000 + static_cast<std::int64_t>(i) * 100;
        frame.geoPos = offset_north_m(fc.motion.geoPos, 5.0, 75.0F);
        task.targetHistory.push_back(frame);
    }

    std::string error;
    require(engine.start(3, task, error), "启动 MidcourseE2e AntiUav 任务失败");

    // 1) 等待中制导初始化并开始下发速度，随后按 100 ms 步进推送第 21+ 帧实时增量目标触发规划与 following
    require(wait_until([&]() { return fc.velocity_calls.load() >= 1; }, std::chrono::milliseconds(500)),
            "MidcourseE2e 中制导未初始化并下发首帧速度");
    std::int64_t next_target_ts = 102000;
    auto push_target_frame = [&]() {
        plane::common::GcsTarget frame;
        frame.trackId = "T3";
        frame.timestamp_ms = next_target_ts;
        next_target_ts += 100;
        frame.geoPos = offset_north_m(fc.motion.geoPos, 5.0, 75.0F);
        bus.publish(plane::communication::events::kGcsTargetReceived, frame);
    };
    const auto follow_deadline = Clock::now() + std::chrono::milliseconds(2000);
    bool auto_lock_seen = false;
    while (Clock::now() < follow_deadline) {
        push_target_frame();
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        std::lock_guard<std::mutex> lock(camera.mutex);
        if (!camera.auto_lock_history.empty() && camera.auto_lock_history.front()) {
            auto_lock_seen = true;
            break;
        }
    }
    require(auto_lock_seen, "MidcourseE2e 中制导满足 following 时未触发自动锁定");
    // 此时导引头尚未光学锁定，不应提前交班，且 E2E 后台预热零飞控输出
    for (int i = 0; i < 3; ++i) {
        push_target_frame();
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
    }
    require(fc.body_rate_count() == 0, "中制导预热期间且未光学锁定时，E2E 不得提前下发 BodyRateThrust");
    require(fc.start_terminal_guidance_calls.load() == 0 && fc.release_offboard_calls.load() == 0,
            "MidcourseE2e 模式不应调用 PX4 末制导接口或释放 Offboard 句柄");

    // 2) 导引头进入有效光学跟踪（预热此时已超过 120 ms），应立即交班至 E2e 并快速输出 BodyRateThrust
    camera.push_optical_frame(/*tracking=*/true, 0.2, -0.1);
    push_target_frame();
    require(wait_until([&]() { return fc.body_rate_count() >= 3; }, std::chrono::milliseconds(300)),
            "MidcourseE2e 光学锁定后未平滑交班给预热 E2E 下发 BodyRateThrust");
    require(fc.start_terminal_guidance_calls.load() == 0 && fc.release_offboard_calls.load() == 0,
            "MidcourseE2e 交班给机载 E2E 不得调用 PX4 Start 或析构重置 Offboard");
    require(fc.clear_offboard_calls.load() == 0, "MidcourseE2e 交班瞬间不得调用 clear_offboard 退回 Hold");
    {
        std::lock_guard<std::mutex> lock(result_mutex);
        require(progress_nodes.size() >= 2 && progress_nodes[progress_nodes.size() - 2] == "Midcourse" &&
                    progress_nodes.back() == "E2e",
                "MidcourseE2e 节点进度应按 Midcourse -> E2e 推进");
    }

    // 2b) 已光学锁定态交班后，E2e 应建立任务云台通道并在锁定期间不发角度；若中途失锁超过 state_timeout_s 应自动恢复凝视重捕
    std::size_t midcourse_e2e_angles_before_loss = 0;
    {
        std::lock_guard<std::mutex> lock(camera.mutex);
        require(camera.task_gimbal_active, "MidcourseE2e 已锁定交班后仍应保持可逆任务云台通道就绪");
        midcourse_e2e_angles_before_loss = camera.gimbal_angle_history.size();
    }
    camera.push_optical_frame(/*tracking=*/false);
    require(wait_until(
                [&]() {
                    std::lock_guard<std::mutex> lock(camera.mutex);
                    return camera.gimbal_angle_history.size() > midcourse_e2e_angles_before_loss;
                },
                std::chrono::milliseconds(300)),
            "MidcourseE2e 交班后若中途失锁，E2e 未自动恢复凝视引导重捕目标");
    camera.push_optical_frame(/*tracking=*/true, 0.1, 0.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    std::size_t midcourse_e2e_angles_after_relock = 0;
    {
        std::lock_guard<std::mutex> lock(camera.mutex);
        midcourse_e2e_angles_after_relock = camera.gimbal_angle_history.size();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    {
        std::lock_guard<std::mutex> lock(camera.mutex);
        require(camera.gimbal_angle_history.size() == midcourse_e2e_angles_after_relock,
                "MidcourseE2e 重新锁定后应立即再次暂停凝视角度下发");
    }

    // 3) 等待末端 e2e_terminal_timeout_ms 到期（不受全程 e2e_timeout_ms=300000 拖长），验证切 Hold 与 UnlockTarget
    require(wait_until(
                [&]() {
                    std::lock_guard<std::mutex> lock(result_mutex);
                    return finished_result.has_value();
                },
                std::chrono::milliseconds(1500)),
            "MidcourseE2e 末端阶段未按 e2e_terminal_timeout_ms 正常超时结束");
    {
        std::lock_guard<std::mutex> lock(result_mutex);
        require(finished_result->status == plane::common::TaskStatus::Failed &&
                    finished_result->currentNode == "E2e" &&
                    finished_result->detail.find("timeout_ms=900") != std::string::npos,
                "MidcourseE2e 末端超时终态或节点上报错误");
    }
    require(fc.clear_offboard_calls.load() >= 1, "MidcourseE2e 末端退出未切回 Hold");
    require(fc.stop_terminal_guidance_calls.load() == 0, "MidcourseE2e 退出不应发送 PX4 末制导 TUNNEL Stop");
    {
        std::lock_guard<std::mutex> lock(camera.mutex);
        require(camera.auto_lock_history.size() == 2 && camera.auto_lock_history[0] && !camera.auto_lock_history[1],
                "MidcourseE2e 退出清理未执行 UnlockTarget");
    }

    engine.stop();
    target_store.stop();
}

void test_midcourse_e2e_optical_loss_exit(const std::string& e2e_config_file, const std::string& log_dir) {
    const std::string midcourse_ini = resolve_existing_file(
        {"lib/midcourse_algorithm.ini",
         "../algorithm/midcourse_alg/config/midcourse_algorithm.ini"});
    const std::string seeker_ini = resolve_existing_file(
        {"config/seekers/aisheng-d75.ini",
         "../common/config/seekers/aisheng-d75.ini"});
    require(!midcourse_ini.empty() && !seeker_ini.empty(), "缺少 midcourse_algorithm.ini 或 aisheng-d75.ini 测试资产");

    const auto case_log_dir = std::filesystem::path(log_dir) / "optical_loss_case";
    std::filesystem::create_directories(case_log_dir);

    plane::core::AppConfig config = make_base_config(e2e_config_file, case_log_dir.string());
    config.anti_uav_guidance_mode = plane::core::AntiUavGuidanceMode::MidcourseE2e;
    config.midcourse_handover_signal = plane::core::MidcourseHandoverSignal::Following;
    config.midcourse_config_file = midcourse_ini;
    config.seeker_config_file = seeker_ini;
    config.e2e_warmup_duration_ms = 120;
    config.e2e_timeout_ms = 300000;
    config.e2e_terminal_timeout_ms = 60000;
    config.e2e_optical_loss_timeout_ms = 220;

    plane::core::EventBus bus;
    FakeFlightControl fc(/*start_streaming=*/true);
    fc.motion.geoPos = plane::common::GeoPoint{30.0, 120.0, 50.0F, 50.0F};
    FakeStateStore state_store(fc);
    FakeSystemParam system_param;
    plane::target::TargetStore target_store(bus, config);
    target_store.start();
    FakeCameraControl camera;
    camera.push_optical_frame(/*tracking=*/false);

    plane::task::TaskExecutionEngine engine(bus, config, fc, state_store, system_param, target_store, camera);
    engine.init();
    engine.start();

    std::mutex result_mutex;
    std::optional<plane::task::TaskEngineResult> finished_result;
    bus.subscribe<plane::task::TaskEngineResult>(plane::task::events::kEngineResult,
                                                 [&](const plane::task::TaskEngineResult& result) {
                                                     std::lock_guard<std::mutex> lock(result_mutex);
                                                     finished_result = result;
                                                 });

    plane::common::TaskInfo task;
    task.taskId = "midcourse-e2e-optical-loss";
    task.taskCode = plane::common::TaskCode::AntiUav;
    task.targetTrackId = "T4";
    task.taskAction = plane::common::TaskAction::Start;
    for (int i = 0; i < 20; ++i) {
        plane::common::GcsTarget frame;
        frame.trackId = "T4";
        frame.timestamp_ms = 200000 + static_cast<std::int64_t>(i) * 100;
        frame.geoPos = offset_north_m(fc.motion.geoPos, 5.0, 75.0F);
        task.targetHistory.push_back(frame);
    }

    std::string error;
    require(engine.start(4, task, error), "启动 MidcourseE2e 失锁退出验证任务失败");
    require(wait_until([&]() { return fc.velocity_calls.load() >= 1; }, std::chrono::milliseconds(500)),
            "MidcourseE2e 失锁验证任务中制导未启动");

    std::int64_t next_target_ts = 202000;
    auto push_target_frame = [&]() {
        plane::common::GcsTarget frame;
        frame.trackId = "T4";
        frame.timestamp_ms = next_target_ts;
        next_target_ts += 100;
        frame.geoPos = offset_north_m(fc.motion.geoPos, 5.0, 75.0F);
        bus.publish(plane::communication::events::kGcsTargetReceived, frame);
    };
    const auto follow_deadline = Clock::now() + std::chrono::milliseconds(2000);
    bool auto_lock_seen = false;
    while (Clock::now() < follow_deadline) {
        push_target_frame();
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        std::lock_guard<std::mutex> lock(camera.mutex);
        if (!camera.auto_lock_history.empty() && camera.auto_lock_history.front()) {
            auto_lock_seen = true;
            break;
        }
    }
    require(auto_lock_seen, "MidcourseE2e 失锁验证任务中制导未触发自动锁定");
    // 后台预热阶段即便一直未光学锁定超过 optical_loss_timeout_ms，也不得误触发失锁退出
    std::this_thread::sleep_for(std::chrono::milliseconds(260));
    {
        std::lock_guard<std::mutex> lock(result_mutex);
        require(!finished_result.has_value(), "MidcourseE2e 后台预热未进入 E2e 前不应触发光学失锁超时");
    }

    // 光学锁定交班进入 E2e
    camera.push_optical_frame(/*tracking=*/true, 0.1, -0.1);
    push_target_frame();
    require(wait_until([&]() { return fc.body_rate_count() >= 3; }, std::chrono::milliseconds(300)),
            "MidcourseE2e 失锁验证任务未交班进入 E2e");

    // 1) 短暂失锁（< 220 ms）后重新锁定，计时器应清零，任务继续运行
    camera.push_optical_frame(/*tracking=*/false);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    camera.push_optical_frame(/*tracking=*/true, 0.05, 0.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    {
        std::lock_guard<std::mutex> lock(result_mutex);
        require(!finished_result.has_value(), "MidcourseE2e 短暂失锁并重锁后应清零计时，不应提前退出");
    }

    // 2) 连续失锁满 optical_loss_timeout_ms（220 ms），应立即结束任务、切 Hold 悬停、UnlockTarget 并落盘 .e2elog
    camera.push_optical_frame(/*tracking=*/false);
    require(wait_until(
                [&]() {
                    std::lock_guard<std::mutex> lock(result_mutex);
                    return finished_result.has_value();
                },
                std::chrono::milliseconds(800)),
            "MidcourseE2e 连续失锁满 optical_loss_timeout_ms 后未自动结束任务");
    {
        std::lock_guard<std::mutex> lock(result_mutex);
        require(finished_result->status == plane::common::TaskStatus::Failed &&
                    finished_result->currentNode == "E2e" &&
                    finished_result->detail.find("导引头连续丢失目标超时") != std::string::npos,
                "MidcourseE2e 连续失锁退出终态或失败原因不符合预期");
    }
    require(fc.clear_offboard_calls.load() >= 1, "MidcourseE2e 连续失锁退出未调用 clear_offboard 切回 Hold 悬停");
    require(fc.stop_terminal_guidance_calls.load() == 0, "MidcourseE2e 失锁退出不应发送 PX4 末制导 TUNNEL Stop");
    {
        std::lock_guard<std::mutex> lock(camera.mutex);
        require(!camera.task_gimbal_active, "MidcourseE2e 连续失锁退出未释放任务云台通道");
        require(camera.auto_lock_history.size() == 2 && camera.auto_lock_history[0] && !camera.auto_lock_history[1],
                "MidcourseE2e 连续失锁退出未执行 UnlockTarget");
    }

    bool found_e2elog = false;
    const auto e2e_log_path = case_log_dir / "e2e";
    if (std::filesystem::exists(e2e_log_path)) {
        for (const auto& entry : std::filesystem::directory_iterator(e2e_log_path)) {
            if (entry.path().extension() == ".e2elog" && entry.file_size() > 0) {
                found_e2elog = true;
                break;
            }
        }
    }
    require(found_e2elog, "MidcourseE2e 连续失锁退出后未发现已刷盘的非空 .e2elog 文件");

    engine.stop();
    target_store.stop();
}

void test_e2e_manual_takeover_stops_immediately_without_false_failure(const std::string& e2e_config_file,
                                                                      const std::string& log_dir) {
    // 1) 运行中触发接管（control_can_advance -> false）：立即停发 BodyRateThrust，不因超时或下发受阻误报 Failed，
    //    abort(true) 立即取消在途执行并完成清理（释放云台、UnlockTarget、clear_offboard）
    {
        const auto case_log_dir = std::filesystem::path(log_dir) / "takeover_active_case";
        std::filesystem::create_directories(case_log_dir);
        plane::core::AppConfig config = make_base_config(e2e_config_file, case_log_dir.string());
        config.e2e_warmup_duration_ms = 50;
        config.e2e_timeout_ms = 250;

        plane::core::EventBus bus;
        FakeFlightControl fc(/*start_streaming=*/true);
        FakeStateStore state_store(fc);
        FakeSystemParam system_param;
        plane::target::TargetStore target_store(bus, config);
        target_store.start();
        FakeCameraControl camera;
        camera.push_optical_frame(/*tracking=*/false);

        plane::task::TaskExecutionEngine engine(bus, config, fc, state_store, system_param, target_store, camera);
        engine.init();
        engine.start();

        std::mutex result_mutex;
        std::optional<plane::task::TaskEngineResult> finished_result;
        bus.subscribe<plane::task::TaskEngineResult>(plane::task::events::kEngineResult,
                                                     [&](const plane::task::TaskEngineResult& result) {
                                                         std::lock_guard<std::mutex> lock(result_mutex);
                                                         finished_result = result;
                                                     });

        plane::common::TaskInfo task;
        task.taskId = "e2e-takeover-active";
        task.taskCode = plane::common::TaskCode::AntiUav;
        task.targetTrackId = "T5";
        task.taskAction = plane::common::TaskAction::Start;
        plane::common::GcsTarget near_target;
        near_target.trackId = "T5";
        near_target.timestamp_ms = 40000;
        near_target.geoPos = offset_north_m(fc.motion.geoPos, 150.0, 50.0F);
        task.targetHistory.push_back(near_target);

        std::string error;
        require(engine.start(5, task, error), "启动 E2E 接管验证任务失败");
        require(wait_until([&]() { return fc.body_rate_count() >= 3; }, std::chrono::milliseconds(300)),
                "E2E 接管验证任务未进入 Active");

        // 模拟飞手切入遥控器：门控关闭后不应继续发角速率，也不应误触发超时失败
        fc.can_advance.store(false, std::memory_order_release);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        const std::size_t count_after_gate = fc.body_rate_count();
        std::this_thread::sleep_for(std::chrono::milliseconds(260));
        require(fc.body_rate_count() == count_after_gate, "接管后 E2E 不得继续下发 BodyRateThrust");
        {
            std::lock_guard<std::mutex> lock(result_mutex);
            require(!finished_result.has_value(), "接管门控期间 E2E 不得抢先上报超时或下发失败");
        }

        const auto abort_start = Clock::now();
        require(engine.abort(/*acknowledge_takeover=*/true), "接管中止 E2E 任务失败");
        const auto abort_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - abort_start).count();
        require(abort_ms < 500, "接管中止 E2E 任务耗时过长，存在阻塞");
        require(fc.cancel_execution_calls.load() >= 1 && fc.canceled_execution_id.load() == 5,
                "halt_tree_locked 未调用 cancel_execution 中断在途飞控等待");
        require(fc.clear_offboard_calls.load() >= 1, "接管中止 E2E 未调用 clear_offboard");
        {
            std::lock_guard<std::mutex> lock(camera.mutex);
            require(!camera.task_gimbal_active, "接管中止 E2E 未释放任务云台通道");
            require(!camera.auto_lock_history.empty() && !camera.auto_lock_history.back(),
                    "接管中止 E2E 未执行 UnlockTarget");
        }

        engine.stop();
        target_store.stop();
    }

    // 2) 预热态激活瞬间遇接管：activate_or_begin 应立即被唤醒返回 false，不干等 500 ms，也不开启云台
    {
        const auto case_log_dir = std::filesystem::path(log_dir) / "takeover_activate_case";
        std::filesystem::create_directories(case_log_dir);
        plane::core::AppConfig config = make_base_config(e2e_config_file, case_log_dir.string());
        config.anti_uav_guidance_mode = plane::core::AntiUavGuidanceMode::MidcourseE2e;
        config.e2e_warmup_duration_ms = 50;

        plane::core::EventBus bus;
        FakeFlightControl fc(/*start_streaming=*/true);
        FakeStateStore state_store(fc);
        plane::target::TargetStore target_store(bus, config);
        target_store.start();
        plane::common::GcsTarget target;
        target.trackId = "T6";
        target.timestamp_ms = 50000;
        target.geoPos = offset_north_m(fc.motion.geoPos, 150.0, 50.0F);
        bus.publish(plane::communication::events::kGcsTargetReceived, target);

        FakeCameraControl camera;
        camera.push_optical_frame(/*tracking=*/true, 0.0, 0.0);
        plane::task::E2eController controller(config, fc, state_store, target_store, camera);

        std::string error;
        require(controller.begin_prewarm("T6", 0, error), "启动 E2E 后台预热失败");
        fc.can_advance.store(false, std::memory_order_release);

        const auto activate_start = Clock::now();
        const bool activated = controller.activate_or_begin("T6", 0, error, /*reattack_fallback_armed=*/false);
        const auto activate_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - activate_start).count();
        require(!activated, "接管门控关闭时 E2E 预热会话不得激活");
        require(activate_ms < 250, "接管时 activate_or_begin 应立即返回，不得干等 500 ms");
        {
            std::lock_guard<std::mutex> lock(camera.mutex);
            require(camera.begin_gimbal_calls == 0 && !camera.task_gimbal_active,
                    "接管拒绝激活时不得开启任务云台通道");
        }
        controller.stop();
        target_store.stop();
    }
}

void test_e2e_handover_on_agl_ceiling(const std::string& e2e_config_file, const std::string& log_dir) {
    // 验证新版四态互斥契约：Warmup 阶段 cmd_type=None/valid=false 正常推进；
    // 进入 Active 后越过 safety/flight_test_strict.ini 的 max_agl_m=150m 触发 EnvelopeHold + Handover 统一交权。
    const auto case_log_dir = std::filesystem::path(log_dir) / "handover_ceiling_case";
    std::filesystem::create_directories(case_log_dir);
    plane::core::AppConfig config = make_base_config(e2e_config_file, case_log_dir.string());
    config.e2e_warmup_duration_ms = 60;
    config.e2e_timeout_ms = 5000;

    plane::core::EventBus bus;
    FakeFlightControl fc(/*start_streaming=*/true);
    FakeStateStore state_store(fc);
    FakeSystemParam system_param;
    plane::target::TargetStore target_store(bus, config);
    target_store.start();
    FakeCameraControl camera;
    camera.push_optical_frame(/*tracking=*/false);

    plane::task::TaskExecutionEngine engine(bus, config, fc, state_store, system_param, target_store, camera);
    engine.init();
    engine.start();

    std::mutex result_mutex;
    std::optional<plane::task::TaskEngineResult> finished_result;
    bus.subscribe<plane::task::TaskEngineResult>(plane::task::events::kEngineResult,
                                                 [&](const plane::task::TaskEngineResult& result) {
                                                     std::lock_guard<std::mutex> lock(result_mutex);
                                                     finished_result = result;
                                                 });

    plane::common::TaskInfo task;
    task.taskId = "e2e-handover-ceiling";
    task.taskCode = plane::common::TaskCode::AntiUav;
    task.targetTrackId = "T-HO";
    task.taskAction = plane::common::TaskAction::Start;
    plane::common::GcsTarget far_target;
    far_target.trackId = "T-HO";
    far_target.timestamp_ms = 70000;
    far_target.geoPos = offset_north_m(fc.motion.geoPos, 260.0, 60.0F);
    task.targetHistory.push_back(far_target);

    std::string error;
    require(engine.start(6, task, error), "启动 Handover 交权验证任务失败");
    require(wait_until([&]() { return fc.body_rate_count() >= 3; }, std::chrono::milliseconds(400)),
            "Warmup 阶段 cmd_type=None/valid=false 应正常推进并在预热后切入 Active");

    // 抬高 AGL 至 165 m（超过 flight_test_strict.ini 的 max_agl_m=150 m），触发算法 Handover 交权。
    fc.set_own_geo(fc.motion.geoPos.latitude, fc.motion.geoPos.longitude, 165.0F, 165.0F);
    require(wait_until(
                [&]() {
                    std::lock_guard<std::mutex> lock(result_mutex);
                    return finished_result.has_value();
                },
                std::chrono::milliseconds(800)),
            "触发 EnvelopeHold + Handover 后 E2E 未立即交权结束任务");
    {
        std::lock_guard<std::mutex> lock(result_mutex);
        require(finished_result->status == plane::common::TaskStatus::Failed, "Handover 交权终态应为 Failed");
        require(finished_result->detail.find("envelope_hold") != std::string::npos,
                "Handover 交权详情应保留 envelope_hold 安全状态");
    }
    require(fc.clear_offboard_calls.load() >= 1, "Handover 交权后未停止 Offboard 切回 Hold");
    {
        std::lock_guard<std::mutex> lock(camera.mutex);
        require(!camera.task_gimbal_active, "Handover 交权后未释放任务云台通道");
    }

    engine.stop();
    target_store.stop();
}

}  // namespace

int main(int argc, char** argv) {
    const std::string e2e_config_file = resolve_e2e_config_path(argc, argv);
    require(std::filesystem::exists(e2e_config_file), "未找到测试使用的 e2e.ini 配置文件");

    const auto temp_dir =
        std::filesystem::temp_directory_path() /
        ("plane_e2e_test_" + std::to_string(Clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(temp_dir);

    const std::string aisheng_seeker_ini =
        resolve_existing_file({"config/seekers/aisheng-d75.ini", "../common/config/seekers/aisheng-d75.ini"});
    require(!aisheng_seeker_ini.empty(), "缺少 aisheng-d75.ini 测试资产");
    const std::string aisheng_e2e_config =
        write_e2e_manifest_for_seeker(e2e_config_file, aisheng_seeker_ini, temp_dir / "e2e_aisheng_d75.ini");

    test_command_tree_plan();
    test_seeker_mismatch_rejected(aisheng_e2e_config, e2e_config_file, temp_dir.string());
    test_strapdown_e2e_configs_load_and_step(e2e_config_file, temp_dir.string());
    test_e2e_auto_track_gaze_handover_and_timeout(aisheng_e2e_config, temp_dir.string());
    test_invalid_receive_time_and_telemetry_timeout(aisheng_e2e_config, temp_dir.string());
    test_midcourse_e2e_prewarm_and_handover(aisheng_e2e_config, temp_dir.string());
    test_midcourse_e2e_optical_loss_exit(aisheng_e2e_config, temp_dir.string());
    test_e2e_manual_takeover_stops_immediately_without_false_failure(aisheng_e2e_config, temp_dir.string());
    test_e2e_handover_on_agl_ceiling(aisheng_e2e_config, temp_dir.string());

    std::error_code ec;
    std::filesystem::remove_all(temp_dir, ec);
    std::printf("e2e_controller_test 全部通过\n");
    return 0;
}

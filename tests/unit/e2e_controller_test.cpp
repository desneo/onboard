#include <spdlog/spdlog.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "camera/camera_control_api.h"
#include "camera/pod_driver.h"
#include "camera/pod_frame_forwarder.h"
#include "communication/communication_events.h"
#include "core/config.h"
#include "core/event_bus.h"
#include "core/module.h"
#include "core/runtime.h"
#include "core/time_utils.h"
#include "flight_control/flight_control_api.h"
#include "geo/geo_tool.h"
#include "state/state_store_api.h"
#include "target/target_store.h"
#include "task/command_tree_plan.h"
#include "task/nodes/e2e_controller.h"
#include "task/nodes/e2e_node.h"

#ifndef PLANE_SOURCE_DIR
#define PLANE_SOURCE_DIR "."
#endif

#ifndef E2E_ALG_SOURCE_DIR
#define E2E_ALG_SOURCE_DIR "../algorithm/e2e_alg"
#endif

namespace {

using namespace std::chrono_literals;

void require(bool cond, const std::string& msg) {
    if (!cond) {
        throw std::runtime_error("断言失败: " + msg);
    }
}

std::string resolve_e2e_data_dir() {
    if (const char* env_dir = std::getenv("E2E_TEST_DATA_DIR"); env_dir && *env_dir) {
        return std::string(env_dir);
    }
    return std::string(E2E_ALG_SOURCE_DIR);
}

std::string resolve_plane_root_dir() {
    if (const char* env_dir = std::getenv("PLANE_TEST_ROOT_DIR"); env_dir && *env_dir) {
        return std::string(env_dir);
    }
    return std::string(PLANE_SOURCE_DIR);
}

class FakePodTransport final : public plane::camera::PodTransport {
   public:
    explicit FakePodTransport(plane::camera::PodFrame rx) : rx_(std::move(rx)) {}
    bool start(std::string&) override { return true; }
    bool send(const plane::camera::PodFrame&, std::string&) override { return true; }
    bool receive(plane::camera::PodFrame& frame) override {
        if (delivered_) return false;
        delivered_ = true;
        frame = rx_;
        return true;
    }
    void stop() override {}

   private:
    plane::camera::PodFrame rx_;
    bool delivered_ = false;
};

plane::camera::PodFrame build_aisheng_104b_frame(bool tracking, double yaw_mis_deg, double pitch_mis_deg) {
    plane::camera::PodFrame f(104, 0);
    f[0] = 0x55;
    f[1] = 0xAA;
    f[2] = 0x68;
    f[3] = 1;
    f[4] = tracking ? 0x01 : 0x00;
    auto put_i16 = [&](std::size_t off, int v) {
        const auto u = static_cast<std::uint16_t>(static_cast<std::int16_t>(v));
        f[off] = static_cast<std::uint8_t>(u & 0xFF);
        f[off + 1] = static_cast<std::uint8_t>((u >> 8) & 0xFF);
    };
    put_i16(17, static_cast<int>(std::lround(pitch_mis_deg * 100.0)));
    put_i16(19, static_cast<int>(std::lround(yaw_mis_deg * 100.0)));
    unsigned sum = 0;
    for (std::size_t i = 3; i + 1 < f.size(); ++i) sum += f[i];
    f[103] = static_cast<std::uint8_t>(sum & 0xFF);
    return f;
}

plane::camera::PodFrame build_zhongke_32b_frame(bool tracking, double yaw_mis_deg, double pitch_mis_deg) {
    plane::camera::PodFrame f(32, 0);
    f[0] = 0xEE;
    f[1] = 0x16;
    f[2] = tracking ? 0x04 : 0x00;
    auto put_i16 = [&](std::size_t off, int v) {
        const auto u = static_cast<std::uint16_t>(static_cast<std::int16_t>(v));
        f[off] = static_cast<std::uint8_t>(u & 0xFF);
        f[off + 1] = static_cast<std::uint8_t>((u >> 8) & 0xFF);
    };
    put_i16(6, static_cast<int>(std::lround(yaw_mis_deg * 20.0)));
    put_i16(8, static_cast<int>(std::lround(pitch_mis_deg * 20.0)));
    unsigned sum = 0;
    for (std::size_t i = 0; i + 1 < f.size(); ++i) sum += f[i];
    f[31] = static_cast<std::uint8_t>(sum & 0xFF);
    return f;
}

class FakeFlightControl final : public plane::flight_control::FlightControlApi {
   public:
    FakeFlightControl() {
        own_high_rate_.local_position_valid = true;
        own_high_rate_.attitude_valid = true;
        own_high_rate_.body_rate_valid = true;
        own_high_rate_.agl_valid = true;
        own_high_rate_.hover_thrust_valid = true;
        own_high_rate_.position_ned_m[0] = 0.0;
        own_high_rate_.position_ned_m[1] = 0.0;
        own_high_rate_.position_ned_m[2] = -35.0;
        own_high_rate_.quaternion_wxyz[0] = 1.0;
        own_high_rate_.agl_m = 35.0;
        own_high_rate_.hover_thrust = 0.22565;

        own_vehicle_.geoPos = {30.0000000, 120.0000000, 35.0, 135.0};
        own_vehicle_.startPos = {30.0000000, 120.0000000, 0.0, 100.0};
    }

    bool arm(std::string&) override { return true; }
    bool disarm(std::string&) override { return true; }
    bool takeoff(float, std::string&) override { return true; }
    bool land(std::string&) override { return true; }
    bool return_to_launch(std::string&) override { return true; }
    bool hold(std::string&) override {
        ++hold_calls_;
        return true;
    }
    bool stop_motor(std::string&) override { return true; }
    bool goto_waypoint(const plane::model::GeoPoint&, std::string&) override { return true; }
    bool execute_route(const std::vector<plane::model::GeoPoint>&, std::string&) override { return true; }
    bool set_ned_velocity(const plane::model::NedVelocity&, std::string&) override {
        ++vel_calls_;
        return true;
    }
    bool set_ned_velocity_acceleration(const plane::algorithm::VelocityAccelerationCommand&, double,
                                       std::string&) override {
        return true;
    }
    bool set_attitude(const plane::flight_control::AttitudeSetpoint&, std::string&) override { return true; }
    bool set_attitude_rate(const plane::flight_control::AttitudeRateSetpoint& sp, std::string&) override {
        if (!std::isfinite(sp.roll_rate_rad_s) || !std::isfinite(sp.pitch_rate_rad_s) ||
            !std::isfinite(sp.yaw_rate_rad_s) || !std::isfinite(sp.thrust_value)) {
            return false;
        }
        ++rate_calls_;
        return true;
    }
    void set_high_rate_own_callback(plane::flight_control::HighRateOwnCallback cb) override {
        std::lock_guard<std::mutex> lock(mu_);
        cb_ = std::move(cb);
    }
    std::optional<plane::flight_control::HighRateOwnTelemetry> latest_high_rate_own() const override {
        std::lock_guard<std::mutex> lock(mu_);
        auto copy = own_high_rate_;
        copy.receive_time_s = plane::core::mono_now_s();
        return copy;
    }
    bool get_cached_flight_control_params(plane::flight_control::FlightControlParams&, std::string&) const override {
        return true;
    }
    void clear_offboard() override { ++clear_calls_; }
    std::string link_state() const override { return "connected"; }
    plane::flight_control::FlightStatus flight_status() const override {
        plane::flight_control::FlightStatus s;
        s.connected = true;
        s.armed = true;
        s.in_air = true;
        return s;
    }
    plane::model::VehicleState own_state() const override {
        std::lock_guard<std::mutex> lock(mu_);
        return own_vehicle_;
    }

    int rate_calls() const { return rate_calls_.load(); }
    int hold_calls() const { return hold_calls_.load(); }
    int clear_calls() const { return clear_calls_.load(); }

   private:
    mutable std::mutex mu_;
    plane::flight_control::HighRateOwnTelemetry own_high_rate_;
    plane::model::VehicleState own_vehicle_;
    plane::flight_control::HighRateOwnCallback cb_;
    std::atomic<int> rate_calls_{0};
    std::atomic<int> vel_calls_{0};
    std::atomic<int> hold_calls_{0};
    std::atomic<int> clear_calls_{0};
};

class FakeStateStore final : public plane::state::StateStoreApi {
   public:
    FakeStateStore() {
        own_.geoPos = {30.0000000, 120.0000000, 35.0, 135.0};
        own_.startPos = {30.0000000, 120.0000000, 0.0, 100.0};
    }
    plane::model::VehicleState own_state() const override { return own_; }
    std::vector<plane::model::VehicleState> peer_states() const override { return {}; }
    bool peer_state(const std::string&, plane::model::VehicleState&) const override { return false; }
    plane::state::GcsLinkState gcs_link() const override { return {true}; }
    void update_own_state(const plane::model::VehicleState& s) override { own_ = s; }
    void update_peer_state(const plane::model::VehicleState&) override {}
    void set_gcs_link_connected(bool) override {}

   private:
    plane::model::VehicleState own_;
};

class FakeCameraControl final : public plane::camera::CameraControlApi {
   public:
    void submit_command(const plane::model::PodCommand&, std::chrono::steady_clock::time_point) override {}
    void set_task_auto_lock_enabled(bool enabled) override {
        std::lock_guard<std::mutex> lock(mu_);
        auto_lock_history_.push_back(enabled);
        auto_lock_enabled_ = enabled;
    }
    std::optional<plane::model::PodState> pod_state() const override {
        plane::model::PodState s;
        s.connected = true;
        s.canMove = can_move_;
        return s;
    }
    bool tracking_valid() const override { return tracking_.load(); }
    bool can_move() const override { return can_move_; }
    std::optional<plane::camera::PodOpticalMeasurement> latest_optical_measurement() const override {
        std::lock_guard<std::mutex> lock(mu_);
        auto m = meas_;
        m.receive_time_s = plane::core::mono_now_s();
        return m;
    }
    void set_optical_measurement_callback(plane::camera::PodOpticalMeasurementCallback cb) override {
        std::lock_guard<std::mutex> lock(mu_);
        cb_ = std::move(cb);
    }
    void begin_task_gimbal_control() override {
        std::lock_guard<std::mutex> lock(mu_);
        ++begin_gimbal_calls_;
    }
    bool set_task_gimbal_angles(std::optional<plane::camera::TaskGimbalAngles> angles) override {
        std::lock_guard<std::mutex> lock(mu_);
        if (angles) {
            last_angles_ = *angles;
            ++angle_calls_;
        }
        return !manual_override_;
    }
    void end_task_gimbal_control() override {
        std::lock_guard<std::mutex> lock(mu_);
        ++end_gimbal_calls_;
    }

    void emit_optical(bool tracking) {
        tracking_.store(tracking);
        plane::camera::PodOpticalMeasurement m;
        plane::camera::PodOpticalMeasurementCallback cb;
        {
            std::lock_guard<std::mutex> lock(mu_);
            meas_.valid = true;
            meas_.connected = true;
            meas_.can_move = can_move_;
            meas_.tracking = tracking;
            meas_.sequence += 1;
            meas_.receive_time_s = plane::core::mono_now_s();
            meas_.frame_pitch_rad = -52.0 * (3.14159265358979323846 / 180.0);
            m = meas_;
            cb = cb_;
        }
        if (cb) cb(m);
    }

    std::vector<bool> auto_lock_history() const {
        std::lock_guard<std::mutex> lock(mu_);
        return auto_lock_history_;
    }
    bool auto_lock_enabled() const {
        std::lock_guard<std::mutex> lock(mu_);
        return auto_lock_enabled_;
    }
    int angle_calls() const {
        std::lock_guard<std::mutex> lock(mu_);
        return angle_calls_;
    }
    int end_gimbal_calls() const {
        std::lock_guard<std::mutex> lock(mu_);
        return end_gimbal_calls_;
    }
    std::optional<plane::camera::TaskGimbalAngles> last_angles() const {
        std::lock_guard<std::mutex> lock(mu_);
        return last_angles_;
    }

   private:
    mutable std::mutex mu_;
    bool can_move_ = true;
    bool manual_override_ = false;
    bool auto_lock_enabled_ = false;
    std::vector<bool> auto_lock_history_;
    std::atomic<bool> tracking_{false};
    plane::camera::PodOpticalMeasurement meas_{true, true, false, true, 1, 0.0};
    plane::camera::PodOpticalMeasurementCallback cb_;
    int begin_gimbal_calls_ = 0;
    int end_gimbal_calls_ = 0;
    int angle_calls_ = 0;
    std::optional<plane::camera::TaskGimbalAngles> last_angles_;
};

/// 生成在基准点正北方向给定水平距离（米）和高程（米）的目标点。
plane::model::GeoPoint make_north_target(double base_lat, double base_lon, double north_m, double altitude_m) {
    // 纬度 1 度约 110852 m（北纬 30 度附近），再用 GeoCalculator 精校一次确保水平距离精度 < 0.1 m。
    plane::model::GeoPoint base{base_lat, base_lon, 0.0, 100.0};
    double dlat = north_m / 111000.0;
    const float alt_f = static_cast<float>(altitude_m);
    plane::model::GeoPoint probe{base_lat + dlat, base_lon, alt_f, alt_f};
    if (north_m > 0.1) {
        const double measured = plane::geo::GeoCalculator::distance_m(base, probe);
        if (measured > 1e-3) {
            dlat *= (north_m / measured);
        }
    }
    return {base_lat + dlat, base_lon, alt_f, alt_f};
}

void test_tree_plan_modes() {
    plane::flight_control::FlightStatus ground_unarmed;
    ground_unarmed.armed = false;
    ground_unarmed.in_air = false;

    const auto two_stage = plane::task::anti_uav_node_names(ground_unarmed, "midcourse");
    require(two_stage == std::vector<std::string>{"Arm", "Takeoff", "WaitTarget", "Midcourse", "TerminalGuidance"},
            "midcourse 任务树节点顺序不匹配");

    const auto e2e_ground = plane::task::anti_uav_node_names(ground_unarmed, "e2e");
    require(e2e_ground == std::vector<std::string>{"Arm", "Takeoff", "WaitTarget", "E2e"},
            "e2e 地面启动任务树节点顺序不匹配");

    plane::flight_control::FlightStatus airborne;
    airborne.armed = true;
    airborne.in_air = true;
    const auto e2e_air = plane::task::anti_uav_node_names(airborne, "e2e");
    require(e2e_air == std::vector<std::string>{"WaitTarget", "E2e"}, "e2e 空中启动任务树节点顺序不匹配");

    const auto check_air = plane::task::anti_uav_node_names(airborne, "e2e_check");
    require(check_air == std::vector<std::string>{"E2e"}, "e2e_check 任务树不应包含 WaitTarget");
}

void test_plane_ini_and_validation() {
    const std::string plane_root = resolve_plane_root_dir();
    const std::string main_ini = plane_root + "/config/plane.ini";
    if (std::filesystem::exists(main_ini)) {
        const auto prev_cwd = std::filesystem::current_path();
        struct CwdGuard {
            std::filesystem::path saved;
            ~CwdGuard() { std::filesystem::current_path(saved); }
        } guard{prev_cwd};
        std::filesystem::current_path(plane_root);

        plane::core::AppConfig cfg;
        const std::vector<std::string> uav2_ips{"192.168.1.101"};
        require(plane::core::load_config(main_ini, cfg, &uav2_ips), "默认 config/plane.ini 匹配 uav2 加载失败");
        require(cfg.plane_id == "uav2", "uav2 身份匹配错误");
        require(cfg.pod_model == "aisheng-d75", "默认 pod_model 应为 aisheng-d75");
        require(cfg.e2e_guidance_mode == "e2e", "e2e 分支默认 guidance_mode 应为 e2e");
        require(cfg.e2e_config_json == "config/e2e/config/gazebo_sim_aisheng_d75.json",
                "默认 config_json 应为 config/e2e/config/gazebo_sim_aisheng_d75.json");
        require(std::abs(cfg.e2e_auto_track_distance_m - 200.0) < 1e-6, "默认 auto_track_distance_m 应为 200.0");
        require(cfg.e2e_timeout_ms == 300000, "默认 e2e.timeout_ms 应为 300000（5 分钟）");

        const auto tmp_dir = std::filesystem::temp_directory_path() / "e2e_cfg_test";
        std::filesystem::create_directories(tmp_dir / "config" / "profiles");
        std::filesystem::copy_file(plane_root + "/config/gimbal.ini", tmp_dir / "config" / "gimbal.ini",
                                   std::filesystem::copy_options::overwrite_existing);
        std::filesystem::copy_file(plane_root + "/config/profiles/sitl_aisheng-d75.ini",
                                   tmp_dir / "config" / "profiles" / "sitl_aisheng-d75.ini",
                                   std::filesystem::copy_options::overwrite_existing);
        const auto bad_ini = tmp_dir / "config" / "bad_plane.ini";
        {
            std::ofstream out(bad_ini);
            out << "[deployment]\n"
                << "profile = config/profiles/sitl_aisheng-d75.ini\n"
                << "gimbal_config_file = config/gimbal.ini\n"
                << "[camera]\npod_state_report_hz = 5\n"
                << "[behavior_tree]\ntree_update_rate_hz = 20\n"
                << "[midcourse]\ntarget_history_size = 20\ntarget_timeout_ms = 5000\n"
                << "[e2e]\nauto_track_distance_m = -5.0\n";
        }
        std::filesystem::current_path(tmp_dir);
        plane::core::AppConfig preserved = cfg;
        require(!plane::core::load_config(bad_ini.string(), preserved, &uav2_ips),
                "负数 auto_track_distance_m 应被拒绝");
        require(std::abs(preserved.e2e_auto_track_distance_m - 200.0) < 1e-6, "加载失败应保留原有效配置");

        const auto bad_timeout_ini = tmp_dir / "config" / "bad_timeout.ini";
        {
            std::ofstream out(bad_timeout_ini);
            out << "[deployment]\n"
                << "profile = config/profiles/sitl_aisheng-d75.ini\n"
                << "gimbal_config_file = config/gimbal.ini\n"
                << "[camera]\npod_state_report_hz = 5\n"
                << "[behavior_tree]\ntree_update_rate_hz = 20\n"
                << "[midcourse]\ntarget_history_size = 20\ntarget_timeout_ms = 5000\n"
                << "[e2e]\ntimeout_ms = -1\n";
        }
        require(!plane::core::load_config(bad_timeout_ini.string(), preserved, &uav2_ips),
                "负数 e2e.timeout_ms 应被拒绝");
        require(preserved.e2e_timeout_ms == 300000, "加载失败应保留原 e2e_timeout_ms");
        std::filesystem::current_path(prev_cwd);
        std::filesystem::remove_all(tmp_dir);
    }
}

void test_pod_fast_decode_misalignment() {
    std::string err;
    auto d75 = plane::camera::make_pod_driver(
        "aisheng-d75", std::make_unique<FakePodTransport>(build_aisheng_104b_frame(true, 3.25, -1.75)), err);
    require(d75 != nullptr, "创建 aisheng-d75 驱动失败: " + err);
    auto t1 = d75->tick(std::chrono::steady_clock::now(), /*include_fields=*/false);
    require(t1.has_value() && t1->tracking_valid && t1->optical.has_value(), "aisheng-d75 decode_fast 未提取失调角");
    require(std::abs(t1->optical->yaw_misalignment_deg - 3.25) < 1e-6 &&
                std::abs(t1->optical->pitch_misalignment_deg - (-1.75)) < 1e-6,
            "aisheng-d75 失调角数值不匹配");

    auto d80 = plane::camera::make_pod_driver(
        "zhongke_d80", std::make_unique<FakePodTransport>(build_zhongke_32b_frame(true, -2.5, 1.5)), err);
    require(d80 != nullptr, "创建 zhongke_d80 驱动失败: " + err);
    auto t2 = d80->tick(std::chrono::steady_clock::now(), /*include_fields=*/false);
    require(t2.has_value() && t2->tracking_valid && t2->optical.has_value(), "zhongke_d80 decode_fast 未提取失调角");
    require(std::abs(t2->optical->yaw_misalignment_deg - (-2.5)) < 1e-6 &&
                std::abs(t2->optical->pitch_misalignment_deg - 1.5) < 1e-6,
            "zhongke_d80 失调角数值不匹配");
}

void test_horizontal_distance_auto_track_and_handover() {
    const std::string e2e_dir = resolve_e2e_data_dir();
    const std::string cfg_json = e2e_dir + "/config/gazebo_sim.json";
    require(std::filesystem::exists(cfg_json), "未找到 E2E 配置: " + cfg_json);

    const auto log_dir = std::filesystem::temp_directory_path() / "e2e_ctrl_ut_logs";
    std::filesystem::create_directories(log_dir);

    plane::core::EventBus bus;
    plane::core::AppConfig cfg;
    cfg.midcourse_target_history_size = 20;
    cfg.midcourse_target_timeout_ms = 5000;
    cfg.e2e_guidance_mode = "e2e";
    cfg.e2e_config_json = cfg_json;
    cfg.e2e_control_hz = 60.0;
    cfg.e2e_warmup_s = 0.08;
    cfg.e2e_v_max_m_s = 40.0;
    cfg.e2e_auto_track_distance_m = 200.0;
    cfg.e2e_gaze_assist_enable = true;
    cfg.e2e_caged_pitch_deg = -52.0;
    cfg.e2e_log_dir = log_dir.string();

    FakeFlightControl fc;
    FakeStateStore state_store;
    plane::target::TargetStore target_store(bus, cfg);
    require(target_store.init() && target_store.start(), "TargetStore 启动失败");
    FakeCameraControl camera;

    plane::task::E2eController ctrl(bus, cfg, fc, state_store, target_store, &camera);
    ctrl.start();

    // 1. 首帧靶机位于水平距离 240 m 处（>= 200 m），不应触发自动跟踪。
    std::int64_t ts_ms = 1000;
    auto publish_target = [&](double north_m, double altitude_m) {
        plane::model::GcsTarget tgt;
        tgt.trackId = "T-200";
        tgt.geoPos = make_north_target(30.0000000, 120.0000000, north_m, altitude_m);
        ts_ms += 200;
        tgt.timestamp_ms = ts_ms;
        bus.publish(plane::communication::events::kGcsTargetReceived, tgt);
    };

    publish_target(240.0, 135.0);

    std::string err;
    require(ctrl.begin("T-200", err), "E2eController::begin 失败: " + err);

    // 等待 Warmup (-52°) 并切入 Active 闭环输出角速率设定值
    std::this_thread::sleep_for(160ms);
    require(ctrl.tick(err) == plane::task::E2eController::TickResult::Running, "控制器应处于 Running: " + err);
    require(fc.rate_calls() > 0, "切入 Active 后应已下发 AttitudeRate 设定值");
    require(camera.angle_calls() > 0, "双轴吊舱预锁凝视应已下发机械角");
    require(camera.auto_lock_history().empty(), "水平距离 240 m (>= 200 m) 时不应触发自动跟踪");

    // 2. 更新靶机至水平距离 185 m (< 200 m)，同时故意设置海拔 800 m（三维斜距 > 680 m，但水平距离 185 m < 200 m）：
    //    按水平距离口径必须立即触发一次 set_task_auto_lock_enabled(true)。
    publish_target(185.0, 800.0);
    std::this_thread::sleep_for(60ms);
    const auto hist1 = camera.auto_lock_history();
    require(hist1.size() == 1 && hist1.front() == true,
            "水平距离 185 m (< 200 m) 时应触发一次 set_task_auto_lock_enabled(true)");

    // 3. 继续推送 150 m 帧，自动锁定已锁存不重复刷命令；随后模拟光学真锁住 (tracking_valid=true)，验证任务云台永久交权。
    publish_target(150.0, 140.0);
    camera.emit_optical(true);
    std::this_thread::sleep_for(50ms);
    require(camera.end_gimbal_calls() >= 1, "光学跟踪有效后应释放任务云台通道");
    const int angles_after_lock = camera.angle_calls();
    camera.emit_optical(false);
    std::this_thread::sleep_for(50ms);
    require(camera.angle_calls() == angles_after_lock, "交权具有不可逆锁存，失锁后也不得抢回任务云台");

    // 4. 停止控制器后应复位 set_task_auto_lock_enabled(false)。
    ctrl.stop();
    const auto hist2 = camera.auto_lock_history();
    require(hist2.size() == 2 && hist2.back() == false && !camera.auto_lock_enabled(),
            "stop() 后应调用 set_task_auto_lock_enabled(false) 复位");

    // 5. 验证 auto_track_distance_m = 0.0 时关闭按距离自动跟踪。
    cfg.e2e_auto_track_distance_m = 0.0;
    FakeCameraControl camera_disabled;
    plane::task::E2eController ctrl_disabled(bus, cfg, fc, state_store, target_store, &camera_disabled);
    ctrl_disabled.start();
    publish_target(80.0, 135.0);
    require(ctrl_disabled.begin("T-200", err), "禁用自动跟踪场景启动失败: " + err);
    std::this_thread::sleep_for(60ms);
    require(camera_disabled.auto_lock_history().empty(), "auto_track_distance_m=0 时不应触发自动跟踪");
    ctrl_disabled.stop();

    target_store.stop();
    target_store.release();
    std::filesystem::remove_all(log_dir);
}

void test_runtime_reverse_destruction_and_idle_stop() {
    std::vector<std::string> destroy_order;
    class TrackingModule final : public plane::core::IModule {
       public:
        TrackingModule(std::string module_name, std::vector<std::string>& order)
            : name_(std::move(module_name)), order_(order) {}
        ~TrackingModule() override { order_.push_back(name_); }
        std::string name() const override { return name_; }
        bool init() override { return true; }
        bool start() override { return true; }
        void stop() override {}
        void release() override {}

       private:
        std::string name_;
        std::vector<std::string>& order_;
    };

    plane::core::Runtime runtime;
    runtime.add_module(std::make_unique<TrackingModule>("flight_control", destroy_order));
    runtime.add_module(std::make_unique<TrackingModule>("camera_control", destroy_order));
    runtime.add_module(std::make_unique<TrackingModule>("task_engine", destroy_order));
    require(runtime.run(), "Runtime::run 应成功");
    runtime.shutdown();
    require(destroy_order == std::vector<std::string>{"task_engine", "camera_control", "flight_control"},
            "Runtime::shutdown 必须按注册逆序析构模块");

    // 额外回归校验：即使依赖模块先于 E2eController 析构，已停止/未启动的 E2eController 析构也不得访问依赖对象。
    plane::core::EventBus bus;
    plane::core::AppConfig cfg;
    FakeStateStore state_store;
    plane::target::TargetStore target_store(bus, cfg);
    auto fc = std::make_unique<FakeFlightControl>();
    auto camera = std::make_unique<FakeCameraControl>();
    auto ctrl = std::make_unique<plane::task::E2eController>(bus, cfg, *fc, state_store, target_store, camera.get());
    ctrl->start();
    ctrl->stop();
    fc.reset();
    camera.reset();
    ctrl.reset();
}

void test_e2e_node_timeout_and_aisheng_d75_config() {
    const std::string e2e_dir = resolve_e2e_data_dir();
    std::string cfg_json = e2e_dir + "/config/gazebo_sim_aisheng_d75.json";
    if (!std::filesystem::exists(cfg_json)) {
        cfg_json = e2e_dir + "/config/gazebo_sim.json";
    }
    require(std::filesystem::exists(cfg_json), "未找到 E2E 配置: " + cfg_json);

    const auto log_dir = std::filesystem::temp_directory_path() / "e2e_node_timeout_ut_logs";
    std::filesystem::create_directories(log_dir);

    plane::core::EventBus bus;
    plane::core::AppConfig cfg;
    cfg.bt_update_rate_hz = 20;
    cfg.midcourse_target_history_size = 20;
    cfg.midcourse_target_timeout_ms = 5000;
    cfg.e2e_guidance_mode = "e2e";
    cfg.e2e_config_json = cfg_json;
    cfg.e2e_control_hz = 60.0;
    cfg.e2e_warmup_s = 0.05;
    cfg.e2e_v_max_m_s = 40.0;
    cfg.e2e_auto_track_distance_m = 200.0;
    cfg.e2e_timeout_ms = 120;
    cfg.e2e_log_dir = log_dir.string();

    FakeFlightControl fc;
    FakeStateStore state_store;
    plane::target::TargetStore target_store(bus, cfg);
    require(target_store.init() && target_store.start(), "TargetStore 启动失败");
    FakeCameraControl camera;
    plane::task::E2eController ctrl(bus, cfg, fc, state_store, target_store, &camera);
    ctrl.start();

    plane::task::SuicideTaskContext ctx;
    ctx.targetTrackId = "T-TIMEOUT";
    BT::NodeConfig node_cfg;
    node_cfg.blackboard = BT::Blackboard::create();
    plane::task::E2eGuidanceNode node("E2e", node_cfg, &fc, &state_store, &cfg, &ctx, &ctrl);

    require(node.executeTick() == BT::NodeStatus::RUNNING, "E2e 节点首次 tick 应返回 RUNNING");
    std::this_thread::sleep_for(160ms);
    require(node.executeTick() == BT::NodeStatus::FAILURE, "超过 e2e.timeout_ms 后 E2e 节点应返回 FAILURE");
    std::string detail;
    require(node_cfg.blackboard->get(plane::task::FlightActionNode::kFailureDetail, detail) &&
                detail.find("超时") != std::string::npos,
            "E2e 超时应写入中文超时失败原因");
    require(fc.clear_calls() >= 1 && fc.hold_calls() >= 1, "E2e 超时应调用 clear_offboard() 并切回 Hold");
    std::string tick_err;
    require(ctrl.tick(tick_err) == plane::task::E2eController::TickResult::Failure,
            "E2e 超时后控制器线程应已停止");

    // timeout_ms = 0 时不触发超时
    cfg.e2e_timeout_ms = 0;
    plane::task::E2eGuidanceNode node_no_timeout("E2e", node_cfg, &fc, &state_store, &cfg, &ctx, &ctrl);
    require(node_no_timeout.executeTick() == BT::NodeStatus::RUNNING, "timeout_ms=0 首次 tick 应返回 RUNNING");
    std::this_thread::sleep_for(80ms);
    require(node_no_timeout.executeTick() == BT::NodeStatus::RUNNING, "timeout_ms=0 时不应超时失败");
    node_no_timeout.haltNode();

    target_store.stop();
    target_store.release();
    std::filesystem::remove_all(log_dir);
}

}  // namespace

int main() {
    spdlog::set_level(spdlog::level::info);
    test_tree_plan_modes();
    test_plane_ini_and_validation();
    test_pod_fast_decode_misalignment();
    test_horizontal_distance_auto_track_and_handover();
    test_runtime_reverse_destruction_and_idle_stop();
    test_e2e_node_timeout_and_aisheng_d75_config();
    SPDLOG_INFO("e2e_controller_test 全部断言通过");
    return 0;
}

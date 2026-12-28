#include <spdlog/spdlog.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "camera/camera_control_api.h"
#include "communication/communication_events.h"
#include "core/config.h"
#include "core/event_bus.h"
#include "core/system_param_api.h"
#include "core/time_utils.h"
#include "flight_control/flight_control_api.h"
#include "state/state_store.h"
#include "target/target_store.h"
#include "task/nodes/onboard_terminal_controller.h"
#include "task/task_events.h"
#include "task/task_execution_engine.h"

namespace {

using namespace std::chrono_literals;

void require(bool condition, const std::string& message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message.c_str());
        std::exit(1);
    }
}

template <typename Pred>
bool wait_until(Pred&& pred, std::chrono::milliseconds timeout = 3000ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(5ms);
    }
    return pred();
}

std::string find_existing_file(std::initializer_list<const char*> candidates) {
    for (const char* candidate : candidates) {
        std::error_code ec;
        if (std::filesystem::is_regular_file(candidate, ec) && !ec) {
            return candidate;
        }
    }
    return {};
}

class FakeFlightControl final : public plane::flight_control::FlightControlApi {
   public:
    FakeFlightControl() {
        status_.connected = true;
        status_.armed = true;
        status_.in_air = true;
        status_.landed_in_air = true;
        status_.flight_mode = "Offboard";
        status_.link_generation = 1;

        motion_.connected = true;
        motion_.in_air = true;
        motion_.position_valid = true;
        motion_.geoPos = {30.0, 120.0, 50.0F, 150.0F};
        motion_.vn_m_s = 20.0;
        motion_.ve_m_s = 0.0;
        motion_.vd_m_s = 0.0;
        motion_.roll_deg = 0.0;
        motion_.pitch_deg = 0.0;
        motion_.yaw_deg = 0.0;
        motion_.roll_rate_rad_s = 0.0;
        motion_.pitch_rate_rad_s = 0.0;
        motion_.yaw_rate_rad_s = 0.0;
        motion_.body_rate_valid = true;
        motion_.receive_time_s = 100.0;

        own_.planeId = "uav1";
        own_.geoPos = motion_.geoPos;
        own_.startPos = {30.0, 120.0, 0.0F, 100.0F};
        own_.vn_m_s = static_cast<float>(motion_.vn_m_s);
        own_.ve_m_s = static_cast<float>(motion_.ve_m_s);
        own_.vd_m_s = static_cast<float>(motion_.vd_m_s);
        own_.flightMode = "Offboard";
        own_.fcLinkState = "connected";
        own_.inair = true;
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

    bool set_ned_velocity(const plane::common::NedVelocity&, std::string&) override {
        ++velocity_calls;
        return true;
    }

    bool set_ned_velocity_acceleration(const plane::common::VelocityCommand&, double, std::string&) override {
        ++velocity_calls;
        return true;
    }

    bool set_attitude(const plane::flight_control::AttitudeSetpoint&, std::string&) override {
        ++attitude_calls;
        return true;
    }

    bool set_acceleration_ned(const plane::common::AccelerationCommand& command, std::string& error) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (fail_acceleration) {
            error = "模拟加速度下发失败";
            return false;
        }
        accel_commands.push_back(command);
        return true;
    }

    bool get_cached_flight_control_params(plane::flight_control::FlightControlParams&, std::string&) const override {
        return true;
    }

    bool start_terminal_guidance(std::uint64_t, std::string&) override {
        ++tunnel_start_calls;
        return true;
    }

    bool stop_terminal_guidance(std::string&) override {
        ++tunnel_stop_calls;
        return true;
    }

    void release_offboard_setpoints() override { ++release_offboard_calls; }

    void clear_offboard() override { ++clear_offboard_calls; }

    std::string link_state() const override { return "connected"; }

    plane::flight_control::FlightStatus flight_status() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return status_;
    }

    plane::common::VehicleState own_state() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return own_;
    }

    plane::flight_control::OwnMotionState own_motion_state() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return motion_;
    }

    void set_motion(const plane::flight_control::OwnMotionState& motion) {
        std::lock_guard<std::mutex> lock(mutex_);
        motion_ = motion;
        status_.connected = motion.connected;
        own_.geoPos = motion.geoPos;
        own_.vn_m_s = static_cast<float>(motion.vn_m_s);
        own_.ve_m_s = static_cast<float>(motion.ve_m_s);
        own_.vd_m_s = static_cast<float>(motion.vd_m_s);
        own_.roll_deg = static_cast<float>(motion.roll_deg);
        own_.pitch_deg = static_cast<float>(motion.pitch_deg);
        own_.yaw_deg = static_cast<float>(motion.yaw_deg);
    }

    std::size_t accel_count() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return accel_commands.size();
    }

    plane::common::AccelerationCommand last_accel() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return accel_commands.empty() ? plane::common::AccelerationCommand{} : accel_commands.back();
    }

    mutable std::mutex mutex_;
    plane::flight_control::FlightStatus status_{};
    plane::flight_control::OwnMotionState motion_{};
    plane::common::VehicleState own_{};
    std::vector<plane::common::AccelerationCommand> accel_commands;
    bool fail_acceleration = false;
    std::atomic<int> velocity_calls{0};
    std::atomic<int> attitude_calls{0};
    std::atomic<int> tunnel_start_calls{0};
    std::atomic<int> tunnel_stop_calls{0};
    std::atomic<int> release_offboard_calls{0};
    std::atomic<int> clear_offboard_calls{0};
};

class FakeCamera final : public plane::camera::CameraControlApi {
   public:
    void submit_command(const plane::common::PodCommand&, std::chrono::steady_clock::time_point) override {}

    void set_task_auto_lock_enabled(bool enabled) override {
        std::lock_guard<std::mutex> lock(mutex_);
        auto_lock_history.push_back(enabled);
    }

    std::optional<plane::common::PodState> pod_state() const override { return std::nullopt; }

    std::optional<plane::camera::PodGimbalState> gimbal_state() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return optical_.gimbal;
    }

    plane::camera::PodOpticalState optical_state() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return optical_;
    }

    bool tracking_valid() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return optical_.connected && optical_.tracking_valid;
    }

    void begin_task_gimbal_control() override { ++gimbal_begin_calls; }
    bool set_task_gimbal_angles(std::optional<plane::camera::TaskGimbalAngles>) override { return true; }
    void end_task_gimbal_control() override { ++gimbal_end_calls; }

    void push_strapdown_frame(bool connected, bool tracking, double yaw_mis_deg, double pitch_mis_deg,
                              double mono_s) {
        std::lock_guard<std::mutex> lock(mutex_);
        optical_.connected = connected;
        optical_.tracking_valid = tracking;
        optical_.yaw_misalignment_deg = yaw_mis_deg;
        optical_.pitch_misalignment_deg = pitch_mis_deg;
        optical_.gimbal.reset();
        optical_.sample_monotonic_s = mono_s;
        ++optical_.frame_sequence;
    }

    void push_platform_frame(bool connected, bool tracking, double yaw_deg, double pitch_deg, double yaw_rate_deg_s,
                             double pitch_rate_deg_s, double mono_s,
                             std::optional<double> los_yaw_rate_deg_s = 0.0,
                             std::optional<double> los_pitch_rate_deg_s = 0.0) {
        std::lock_guard<std::mutex> lock(mutex_);
        optical_.connected = connected;
        optical_.tracking_valid = tracking;
        optical_.yaw_misalignment_deg = 0.0;
        optical_.pitch_misalignment_deg = 0.0;
        optical_.gimbal = plane::camera::PodGimbalState{
            yaw_deg, pitch_deg, yaw_rate_deg_s, pitch_rate_deg_s, static_cast<std::int64_t>(mono_s * 1000.0),
            los_yaw_rate_deg_s, los_pitch_rate_deg_s};
        optical_.sample_monotonic_s = mono_s;
        ++optical_.frame_sequence;
    }

    mutable std::mutex mutex_;
    plane::camera::PodOpticalState optical_{};
    std::vector<bool> auto_lock_history;
    std::atomic<int> gimbal_begin_calls{0};
    std::atomic<int> gimbal_end_calls{0};
};

class FakeSystemParam final : public plane::core::SystemParamApi {
   public:
    plane::common::SystemParam current() const override { return {20.0}; }
};

std::string write_ini_file(const std::filesystem::path& dir, const std::string& name, const std::string& body) {
    const auto path = dir / name;
    std::ofstream out(path);
    require(out.is_open(), "无法写入测试 INI: " + path.string());
    out << "[terminal_algorithm]\n" << body;
    return path.string();
}

plane::core::AppConfig make_base_config(const std::string& pod_model, const std::string& terminal_ini) {
    plane::core::AppConfig config;
    config.plane_id = "uav1";
    config.pod_model = pod_model;
    config.anti_uav_guidance_mode = plane::core::AntiUavGuidanceMode::MidcourseOnboardTerminal;
    config.bt_update_rate_hz = 20;
    config.midcourse_target_history_size = 5;
    config.midcourse_target_timeout_ms = 5000;
    config.midcourse_init_timeout_ms = 5000;
    config.midcourse_handover_signal = plane::core::MidcourseHandoverSignal::Following;
    config.midcourse_enter_on_handover = true;
    config.onboard_terminal_config_file = terminal_ini;
    config.onboard_terminal_control_rate_hz = 50;
    config.onboard_terminal_timeout_ms = 5000;
    return config;
}

void test_seeker_type_mismatch_rejected(const std::filesystem::path& dir) {
    const std::string strapdown_ini = write_ini_file(dir, "mismatch_strapdown.ini",
                                                     "seeker_type = strapdown\n"
                                                     "ready_min_height_m = 10.0\n"
                                                     "ready_lock_frames = 2\n");
    auto config = make_base_config("aisheng-d75", strapdown_ini);
    FakeFlightControl fc;
    FakeCamera camera;
    plane::task::OnboardTerminalController controller(config, fc, camera);
    std::string error;
    require(!controller.begin_standby(error), "seeker_type 与 pod_model 不一致必须拒绝");
    require(error.find("不一致") != std::string::npos, "错误文案应提示不一致: " + error);

    const std::string gimbal_ini = write_ini_file(dir, "zhongke_gimbal.ini",
                                                  "seeker_type = two_axis_gimbal\n"
                                                  "ready_min_height_m = 10.0\n"
                                                  "ready_lock_frames = 2\n");
    auto zk_cfg = make_base_config("zhongke_d80", gimbal_ini);
    plane::task::OnboardTerminalController zk_ctrl(zk_cfg, fc, camera);
    require(!zk_ctrl.begin_standby(error), "非艾晟两轴导引头（如 zhongke_d80）必须被机载末制导拒绝");
    require(error.find("艾晟 D65/D75") != std::string::npos, "错误文案应提示仅支持艾晟 D65/D75: " + error);
}

void test_strapdown_standby_activate_and_timeout(const std::filesystem::path& dir) {
    const std::string ini = write_ini_file(dir, "strapdown_ok.ini",
                                           "seeker_type = strapdown\n"
                                           "nav_ratio = 4.0\n"
                                           "a_axial_m_s2 = 6.0\n"
                                           "vc_mode = geometric\n"
                                           "seeker_timeout_s = 0.25\n"
                                           "ready_min_height_m = 10.0\n"
                                           "ready_height_hysteresis_m = 2.0\n"
                                           "ready_lock_frames = 2\n");
    auto config = make_base_config("jielian_a2416a", ini);
    config.onboard_terminal_timeout_ms = 5000;
    FakeFlightControl fc;
    FakeCamera camera;
    plane::task::OnboardTerminalController controller(config, fc, camera);

    std::string error;
    require(controller.begin_standby(error), "捷联 begin_standby 失败: " + error);
    // 未 ready 时直接 activate 应失败。
    require(!controller.activate(error), "无锁定时 activate 必须失败");
    require(controller.begin_standby(error), "重新 begin_standby 失败: " + error);

    // 连续喂 3 帧有效锁定帧，等待算法进入 ready=true。
    double mono_s = 10.0;
    for (int i = 0; i < 4; ++i) {
        mono_s += 0.02;
        camera.push_strapdown_frame(true, true, 0.0, 0.0, mono_s);
        std::this_thread::sleep_for(25ms);
    }
    require(wait_until([&]() {
                const auto st = controller.latest_status();
                return st.state == plane::algorithm::TerminalState::NotStarted && st.ready;
            }),
            "捷联连续锁定后应进入 ready=true");
    require(fc.accel_count() == 0, "Standby 阶段禁止下发飞控加速度");

    require(controller.activate(error), "捷联 activate 失败: " + error);
    for (int i = 0; i < 6; ++i) {
        mono_s += 0.02;
        camera.push_strapdown_frame(true, true, 0.0, 0.0, mono_s);
        std::this_thread::sleep_for(20ms);
    }
    require(fc.accel_count() >= 3, "打击段应持续 50Hz 下发 NED 加速度");
    const auto accel = fc.last_accel();
    require(std::abs(accel.an_m_s2 - 6.0) < 1e-3 && std::abs(accel.ae_m_s2) < 1e-3 && std::abs(accel.ad_m_s2) < 1e-3,
            "零失调角水平姿态轴向加速度应约等于 [6, 0, 0]");

    // 停止喂帧，验证超过 seeker_timeout_s(0.25s) 触发 SeekerTimeout 失败并退出 Offboard。
    std::string poll_error;
    require(wait_until([&]() {
                return controller.poll(poll_error) == plane::task::OnboardTerminalController::Status::Failure;
            }, 2000ms),
            "断帧超过 seeker_timeout_s 应触发失败");
    require(poll_error.find("SeekerTimeout") != std::string::npos, "失败原因应含 SeekerTimeout: " + poll_error);
    require(fc.clear_offboard_calls.load() >= 1, "失败退出应调用 clear_offboard");
    controller.stop();
}

void test_platform_strike_and_target_lost(const std::filesystem::path& dir) {
    const std::string ini = write_ini_file(dir, "platform_ok.ini",
                                           "seeker_type = two_axis_gimbal\n"
                                           "nav_ratio = 4.0\n"
                                           "a_axial_m_s2 = 8.0\n"
                                           "vc_mode = geometric\n"
                                           "seeker_timeout_s = 0.3\n"
                                           "ready_min_height_m = 10.0\n"
                                           "ready_lock_frames = 2\n");
    auto config = make_base_config("aisheng-d75", ini);
    FakeFlightControl fc;
    FakeCamera camera;
    plane::task::OnboardTerminalController controller(config, fc, camera);

    std::string error;
    require(controller.begin_standby(error), "平台 begin_standby 失败: " + error);

    double mono_s = 20.0;
    for (int i = 0; i < 4; ++i) {
        mono_s += 0.02;
        camera.push_platform_frame(true, true, 0.0, 0.0, 0.0, 0.0, mono_s);
        std::this_thread::sleep_for(25ms);
    }
    require(wait_until([&]() { return controller.latest_status().ready; }), "平台两帧锁定后应 ready");
    require(controller.activate(error), "平台 activate 失败: " + error);

    mono_s += 0.02;
    camera.push_platform_frame(true, true, 0.0, 0.0, 0.0, 0.0, mono_s);
    std::this_thread::sleep_for(40ms);
    require(fc.accel_count() >= 1, "平台打击段应下发加速度");
    require(std::abs(fc.last_accel().an_m_s2 - 8.0) < 1e-3, "平台零位轴向加速度应约等于 8.0");

    // 平台帧 valid=true 但 locked=false -> 立即触发 TargetLost。
    mono_s += 0.02;
    camera.push_platform_frame(true, false, 0.0, 0.0, 0.0, 0.0, mono_s);
    std::string poll_error;
    require(wait_until([&]() {
                return controller.poll(poll_error) == plane::task::OnboardTerminalController::Status::Failure;
            }, 1000ms),
            "平台失锁应立即触发失败");
    require(poll_error.find("TargetLost") != std::string::npos, "失败原因应含 TargetLost: " + poll_error);
    controller.stop();
}

void test_platform_upward_mount_from_ini(const std::filesystem::path& dir) {
    const std::string ini = write_ini_file(dir, "platform_upward.ini",
                                           "seeker_type = two_axis_gimbal\n"
                                           "gimbal_mount_pitch_deg = 90.0\n"
                                           "gimbal_mount_yaw_deg = 0.0\n"
                                           "nav_ratio = 4.0\n"
                                           "a_axial_m_s2 = 8.0\n"
                                           "vc_mode = geometric\n"
                                           "seeker_timeout_s = 0.3\n"
                                           "ready_min_height_m = 10.0\n"
                                           "ready_lock_frames = 2\n");
    auto config = make_base_config("aisheng-d75", ini);
    FakeFlightControl fc;
    FakeCamera camera;
    plane::task::OnboardTerminalController controller(config, fc, camera);

    std::string error;
    require(controller.begin_standby(error), "顶装平台 begin_standby 失败: " + error);
    double mono_s = 25.0;
    for (int i = 0; i < 4; ++i) {
        mono_s += 0.02;
        camera.push_platform_frame(true, true, 0.0, 0.0, 0.0, 0.0, mono_s);
        std::this_thread::sleep_for(25ms);
    }
    require(wait_until([&]() { return controller.latest_status().ready; }), "顶装平台两帧锁定后应 ready");
    require(controller.activate(error), "顶装平台 activate 失败: " + error);

    mono_s += 0.02;
    camera.push_platform_frame(true, true, 0.0, 0.0, 0.0, 0.0, mono_s);
    std::this_thread::sleep_for(40ms);
    require(fc.accel_count() >= 1, "顶装平台打击段应下发加速度");
    const auto accel = fc.last_accel();
    require(std::abs(accel.an_m_s2) < 1e-3 && std::abs(accel.ae_m_s2) < 1e-3 && std::abs(accel.ad_m_s2 + 8.0) < 1e-3,
            "顶装 gimbal_mount_pitch_deg=90 在框架零位(0,0)轴向加速度应约等于 [0, 0, -8.0]");
    controller.stop();

    // 随包分档 INI 冒烟加载校验
    const std::string shipped_gimbal =
        find_existing_file({"lib/terminal_two_axis_gimbal.ini",
                            "../algorithm/terminal_alg/config/terminal_two_axis_gimbal.ini"});
    const std::string shipped_strapdown =
        find_existing_file({"lib/terminal_strapdown.ini",
                            "../algorithm/terminal_alg/config/terminal_strapdown.ini"});
    require(!shipped_gimbal.empty() && !shipped_strapdown.empty(),
            "缺少随包分档配置文件 terminal_two_axis_gimbal.ini 或 terminal_strapdown.ini");
    {
        auto d75_cfg = make_base_config("aisheng-d75", shipped_gimbal);
        plane::task::OnboardTerminalController d75_ctrl(d75_cfg, fc, camera);
        require(d75_ctrl.begin_standby(error), "随包 terminal_two_axis_gimbal.ini 初始化失败: " + error);
        d75_ctrl.stop();
    }
    {
        auto jl_cfg = make_base_config("jielian_a2416a", shipped_strapdown);
        plane::task::OnboardTerminalController jl_ctrl(jl_cfg, fc, camera);
        require(jl_ctrl.begin_standby(error), "随包 terminal_strapdown.ini 初始化失败: " + error);
        jl_ctrl.stop();
    }
}

void test_platform_inertial_los_and_body_rate_isolation(const std::filesystem::path& dir) {
    const std::string ini = write_ini_file(dir, "platform_inertial_los.ini",
                                           "seeker_type = two_axis_gimbal\n"
                                           "gimbal_mount_pitch_deg = 90.0\n"
                                           "gimbal_mount_yaw_deg = 0.0\n"
                                           "nav_ratio = 4.0\n"
                                           "a_max_m_s2 = 0.0\n"
                                           "slew_rate_m_s3 = 0.0\n"
                                           "a_axial_m_s2 = 5.0\n"
                                           "vc_mode = geometric\n"
                                           "seeker_timeout_s = 0.4\n"
                                           "ready_min_height_m = 10.0\n"
                                           "ready_lock_frames = 2\n");
    auto config = make_base_config("aisheng-d65", ini);
    FakeFlightControl fc;
    auto motion = fc.own_motion_state();
    // 注入大幅非零机体角速度，验证新版平台通道完全不叠加 omega_body_rad_s。
    motion.roll_rate_rad_s = 1.5;
    motion.pitch_rate_rad_s = -1.2;
    motion.yaw_rate_rad_s = 2.0;
    motion.body_rate_valid = true;
    fc.set_motion(motion);

    FakeCamera camera;
    plane::task::OnboardTerminalController controller(config, fc, camera);
    std::string error;
    require(controller.begin_standby(error), "D65 惯性 LOS begin_standby 失败: " + error);

    // 朝天安装(90°)下框架俯仰 -45°、方位 0° -> rhat_ned = (cos45°, 0, -sin45°)，即正北仰角 45°。
    // 陀螺仪字段填 0（模拟实机空报文），惯性视线方位变化率 10 deg/s、俯仰变化率 0 deg/s。
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double expected_an = 5.0 * std::cos(45.0 * kDegToRad);
    const double expected_ae = 40.0 * (10.0 * kDegToRad);
    const double expected_ad = -5.0 * std::sin(45.0 * kDegToRad);

    double mono_s = 26.0;
    for (int i = 0; i < 4; ++i) {
        mono_s += 0.02;
        camera.push_platform_frame(true, true, 0.0, -45.0, 0.0, 0.0, mono_s, 10.0, 0.0);
        std::this_thread::sleep_for(25ms);
    }
    require(wait_until([&]() { return controller.latest_status().ready; }), "D65 惯性 LOS 应进入 ready");
    require(controller.activate(error), "D65 惯性 LOS activate 失败: " + error);

    mono_s += 0.02;
    camera.push_platform_frame(true, true, 0.0, -45.0, 0.0, 0.0, mono_s, 10.0, 0.0);
    std::this_thread::sleep_for(45ms);
    require(fc.accel_count() >= 1, "D65 惯性 LOS 打击段应下发加速度");
    const auto accel_with_body_rate = fc.last_accel();
    require(std::abs(accel_with_body_rate.an_m_s2 - expected_an) < 1e-3 &&
                std::abs(accel_with_body_rate.ae_m_s2 - expected_ae) < 1e-3 &&
                std::abs(accel_with_body_rate.ad_m_s2 - expected_ad) < 1e-3,
            "D65 惯性 LOS 加速度解算与解析真值不符或受 omega_body 干扰");

    // 取消机体角速度有效性后，平台式应继续正常下发一致的加速度指令。
    motion.body_rate_valid = false;
    fc.set_motion(motion);
    const std::size_t before = fc.accel_count();
    for (int i = 0; i < 4; ++i) {
        mono_s += 0.02;
        camera.push_platform_frame(true, true, 0.0, -45.0, 0.0, 0.0, mono_s, 10.0, 0.0);
        std::this_thread::sleep_for(25ms);
    }
    std::string poll_error;
    require(controller.poll(poll_error) == plane::task::OnboardTerminalController::Status::Running,
            "平台式在 body_rate_valid=false 时不应失败: " + poll_error);
    require(fc.accel_count() > before, "平台式在 body_rate_valid=false 时应继续下发加速度");
    const auto accel_without_body_rate = fc.last_accel();
    require(std::abs(accel_without_body_rate.an_m_s2 - expected_an) < 1e-3 &&
                std::abs(accel_without_body_rate.ae_m_s2 - expected_ae) < 1e-3 &&
                std::abs(accel_without_body_rate.ad_m_s2 - expected_ad) < 1e-3,
            "平台式去除 body_rate_valid 后加速度输出发生变化");
    controller.stop();
}

void test_body_rate_invalid_and_timeout(const std::filesystem::path& dir) {
    // 1) 捷联式仍强制要求 body_rate_valid=true。
    {
        const std::string strapdown_ini = write_ini_file(dir, "strapdown_body_rate.ini",
                                                         "seeker_type = strapdown\n"
                                                         "a_axial_m_s2 = 5.0\n"
                                                         "vc_mode = geometric\n"
                                                         "seeker_timeout_s = 0.5\n"
                                                         "ready_min_height_m = 10.0\n"
                                                         "ready_lock_frames = 1\n");
        auto config = make_base_config("jielian_a2416a", strapdown_ini);
        FakeFlightControl fc;
        FakeCamera camera;
        auto motion = fc.own_motion_state();
        motion.body_rate_valid = false;
        fc.set_motion(motion);

        plane::task::OnboardTerminalController controller(config, fc, camera);
        std::string error;
        require(controller.begin_standby(error), "捷联 begin_standby 失败: " + error);
        camera.push_strapdown_frame(true, true, 0.0, 0.0, 30.0);
        std::this_thread::sleep_for(60ms);
        require(!controller.latest_status().ready, "捷联在 body_rate_valid=false 时不应进入 ready");

        motion.body_rate_valid = true;
        fc.set_motion(motion);
        camera.push_strapdown_frame(true, true, 0.0, 0.0, 30.05);
        require(wait_until([&]() { return controller.latest_status().ready; }), "捷联恢复 body_rate_valid 后应进入 ready");
        controller.stop();
    }

    // 2) 艾晟两轴平台在 body_rate_valid=false 时仍可就绪打击，并验证 onboard_terminal.timeout_ms 超时退出。
    const std::string ini = write_ini_file(dir, "timeout_case.ini",
                                           "seeker_type = two_axis_gimbal\n"
                                           "a_axial_m_s2 = 5.0\n"
                                           "vc_mode = geometric\n"
                                           "seeker_timeout_s = 0.5\n"
                                           "ready_min_height_m = 10.0\n"
                                           "ready_lock_frames = 1\n");
    auto config = make_base_config("aisheng-d65", ini);
    config.onboard_terminal_timeout_ms = 120;
    FakeFlightControl fc;
    FakeCamera camera;
    auto motion = fc.own_motion_state();
    motion.body_rate_valid = false;
    fc.set_motion(motion);

    plane::task::OnboardTerminalController controller(config, fc, camera);
    std::string error;
    require(controller.begin_standby(error), "平台 begin_standby 失败: " + error);
    camera.push_platform_frame(true, true, 0.0, 0.0, 0.0, 0.0, 31.0, 0.0, 0.0);
    require(wait_until([&]() { return controller.latest_status().ready; }),
            "艾晟平台在 body_rate_valid=false 时应正常进入 ready");
    require(controller.activate(error), "平台 activate 失败: " + error);

    std::string poll_error;
    require(wait_until([&]() {
                camera.push_platform_frame(true, true, 0.0, 0.0, 0.0, 0.0, plane::core::now_ms() / 1000.0, 0.0, 0.0);
                return controller.poll(poll_error) == plane::task::OnboardTerminalController::Status::Failure;
            }, 1500ms),
            "超过 onboard_terminal.timeout_ms 应触发安全退出");
    require(poll_error.find("超时") != std::string::npos, "失败原因应含超时: " + poll_error);
    controller.stop();
}

void test_midcourse_terminal_full_handover(const std::filesystem::path& dir) {
    const std::string midcourse_ini = find_existing_file(
        {"lib/midcourse_algorithm.ini", "../algorithm/midcourse_alg/config/midcourse_algorithm.ini"});
    const std::string seeker_ini =
        find_existing_file({"config/seekers/aisheng-d75.ini", "../common/config/seekers/aisheng-d75.ini"});
    require(!midcourse_ini.empty() && !seeker_ini.empty(), "缺少 midcourse_algorithm.ini 或 aisheng-d75.ini 资产");

    const std::string terminal_ini = write_ini_file(dir, "handover_platform.ini",
                                                    "seeker_type = two_axis_gimbal\n"
                                                    "gimbal_mount_pitch_deg = 90.0\n"
                                                    "gimbal_mount_yaw_deg = 0.0\n"
                                                    "nav_ratio = 4.0\n"
                                                    "a_axial_m_s2 = 6.0\n"
                                                    "vc_mode = own_speed\n"
                                                    "seeker_timeout_s = 0.5\n"
                                                    "ready_min_height_m = 10.0\n"
                                                    "ready_lock_frames = 2\n");

    auto config = make_base_config("aisheng-d75", terminal_ini);
    config.midcourse_config_file = midcourse_ini;
    config.seeker_config_file = seeker_ini;
    config.midcourse_target_history_size = 20;
    config.midcourse_handover_signal = plane::core::MidcourseHandoverSignal::Following;

    plane::core::EventBus bus;
    FakeFlightControl fc;
    auto motion = fc.own_motion_state();
    motion.geoPos = {30.0, 120.0, 50.0F, 50.0F};
    motion.vn_m_s = 0.0;
    motion.ve_m_s = 0.0;
    motion.vd_m_s = 0.0;
    fc.set_motion(motion);
    fc.own_.startPos = {30.0, 120.0, 0.0F, 0.0F};

    FakeCamera camera;
    FakeSystemParam sys_param;
    plane::state::StateStore state_store(bus, config);
    state_store.set_own_state_provider([&]() { return fc.own_state(); });
    plane::target::TargetStore target_store(bus, config);
    require(target_store.init() && target_store.start(), "TargetStore 启动失败");
    plane::task::TaskExecutionEngine engine(bus, config, fc, state_store, sys_param, target_store, camera);
    require(engine.init() && engine.start(), "TaskExecutionEngine 启动失败");

    std::vector<std::string> visited_nodes;
    std::mutex nodes_mutex;
    auto progress_sub = bus.subscribe_scoped<plane::task::TaskProgress>(
        plane::task::events::kExecutionProgress, [&](const plane::task::TaskProgress& progress) {
            std::lock_guard<std::mutex> lock(nodes_mutex);
            visited_nodes.push_back(progress.currentNode);
        });

    // 预置 20 帧位于本机正上方偏北 5 m、高度 75 m 的靶机历史，使顶装两轴中制导快速进入 following。
    const plane::common::GeoPoint target_geo{30.0 + 5.0 / 111320.0, 120.0, 75.0F, 75.0F};
    plane::common::TaskInfo task;
    task.taskId = "task-term-1";
    task.taskCode = plane::common::TaskCode::AntiUav;
    task.taskAction = plane::common::TaskAction::Start;
    task.targetTrackId = "trk-1";
    std::int64_t next_ts = 100000;
    for (int i = 0; i < 20; ++i) {
        plane::common::GcsTarget t;
        t.trackId = "trk-1";
        t.timestamp_ms = next_ts;
        next_ts += 100;
        t.geoPos = target_geo;
        task.targetHistory.push_back(t);
    }

    // 后台持续推送平台锁定帧
    std::atomic<bool> keep_feeding{true};
    std::thread feeder([&]() {
        double mono_s = 100.0;
        while (keep_feeding.load()) {
            mono_s += 0.02;
            camera.push_platform_frame(true, true, 0.0, 0.0, 0.0, 0.0, mono_s);
            std::this_thread::sleep_for(20ms);
        }
    });

    std::string error;
    require(engine.start(1, task, error), "启动 AntiUav(midcourse_onboard_terminal) 任务失败: " + error);
    require(wait_until([&]() { return fc.velocity_calls.load() >= 1; }, 1000ms),
            "MidcourseOnboardTerminal 中制导未初始化并下发首帧速度");

    // 持续推送第 21+ 帧实时增量目标触发规划与 following，直至交班进入 OnboardTerminal。
    const auto handover_deadline = std::chrono::steady_clock::now() + 5000ms;
    bool entered_onboard_terminal = false;
    while (std::chrono::steady_clock::now() < handover_deadline) {
        plane::common::GcsTarget frame;
        frame.trackId = "trk-1";
        frame.timestamp_ms = next_ts;
        next_ts += 100;
        frame.geoPos = target_geo;
        bus.publish(plane::communication::events::kGcsTargetReceived, frame);
        std::this_thread::sleep_for(50ms);
        std::lock_guard<std::mutex> lock(nodes_mutex);
        for (const auto& node : visited_nodes) {
            if (node == "OnboardTerminal") {
                entered_onboard_terminal = true;
                break;
            }
        }
        if (entered_onboard_terminal) break;
    }
    require(entered_onboard_terminal, "midcourse_onboard_terminal 任务应完成交班进入 OnboardTerminal 节点");
    require(wait_until([&]() { return fc.accel_count() >= 3; }, 2000ms),
            "进入 OnboardTerminal 后应持续下发 NED 加速度");
    require(fc.tunnel_start_calls.load() == 0, "midcourse_onboard_terminal 模式不得下发飞控 TUNNEL Start");
    require(fc.release_offboard_calls.load() == 0, "midcourse_onboard_terminal 交班不得释放 Offboard 句柄");

    require(engine.abort(), "中止任务失败");
    keep_feeding.store(false);
    if (feeder.joinable()) feeder.join();

    require(fc.tunnel_stop_calls.load() == 0, "midcourse_onboard_terminal 退出清理不得下发飞控 TUNNEL Stop");
    require(fc.clear_offboard_calls.load() >= 1, "退出清理应停止 Offboard");
    engine.stop();
    target_store.stop();
}

void test_strapdown_coast_on_brief_loss_and_recover(const std::filesystem::path& dir) {
    // 验证新版 terminal_alg 失锁滑行行为（kSeekerCoastDelayS = 0.1 s）：
    // 短暂断帧超过 0.1 s 但未超过 seeker_timeout_s 时不提前判败，加速度按 slew_rate 向零滑行，
    // 恢复锁定帧后平滑恢复跟踪；继续断帧超过 seeker_timeout_s 后正常触发 SeekerTimeout。
    const std::string ini = write_ini_file(dir, "strapdown_coast.ini",
                                           "seeker_type = strapdown\n"
                                           "strapdown_mount_pitch_deg = 0.0\n"
                                           "strapdown_mount_yaw_deg = 0.0\n"
                                           "nav_ratio = 4.0\n"
                                           "a_max_m_s2 = 10.0\n"
                                           "slew_rate_m_s3 = 30.0\n"
                                           "boresight_bias_k_eps = 6.0\n"
                                           "fov_half_deg = 15.0\n"
                                           "vc_mode = geometric\n"
                                           "a_axial_m_s2 = 6.0\n"
                                           "seeker_timeout_s = 0.40\n"
                                           "ready_min_height_m = 10.0\n"
                                           "ready_lock_frames = 2\n");
    auto config = make_base_config("jielian_a2416a", ini);
    config.onboard_terminal_timeout_ms = 5000;
    FakeFlightControl fc;
    FakeCamera camera;
    plane::task::OnboardTerminalController controller(config, fc, camera);

    std::string error;
    require(controller.begin_standby(error), "捷联滑行用例 begin_standby 失败: " + error);
    double mono_s = 40.0;
    for (int i = 0; i < 4; ++i) {
        mono_s += 0.02;
        camera.push_strapdown_frame(true, true, 0.0, 0.0, mono_s);
        std::this_thread::sleep_for(25ms);
    }
    require(wait_until([&]() { return controller.latest_status().ready; }), "捷联滑行用例未进入 ready");
    require(controller.activate(error), "捷联滑行用例 activate 失败: " + error);

    // 首拍同样受 slew_rate(30 m/s³ * 0.02 s = 0.6 m/s²) 限幅，从 0 平滑爬升；需至少 10 拍(200 ms)达 6.0 m/s²。
    require(fc.accel_count() >= 1 && fc.last_accel().an_m_s2 <= 1.2,
            "首拍应受 slew_rate 限幅从 0 起步，不得瞬时阶跃至满值");
    for (int i = 0; i < 14; ++i) {
        mono_s += 0.02;
        camera.push_strapdown_frame(true, true, 0.0, 0.0, mono_s);
        std::this_thread::sleep_for(20ms);
    }
    require(fc.last_accel().an_m_s2 > 5.0, "稳定锁定时轴向加速度应接近 6.0 m/s²");

    // 暂停有效帧 220 ms（> 0.1 s 滑行去抖，且 < 0.40 s 超时），验证按 slew_rate 向零衰减且保持 Running。
    std::this_thread::sleep_for(220ms);
    std::string poll_error;
    require(controller.poll(poll_error) == plane::task::OnboardTerminalController::Status::Running,
            "未达 seeker_timeout_s 滑行期间不应判败: " + poll_error);
    const auto coast_accel = fc.last_accel();
    require(std::abs(coast_accel.an_m_s2) < 4.5, "进入失锁滑行后加速度应明显向零衰减");

    // 超时前恢复锁定帧，验证平滑恢复正常输出而不误触发 SeekerTimeout。
    for (int i = 0; i < 12; ++i) {
        mono_s += 0.02;
        camera.push_strapdown_frame(true, true, 0.0, 0.0, mono_s);
        std::this_thread::sleep_for(20ms);
    }
    require(controller.poll(poll_error) == plane::task::OnboardTerminalController::Status::Running,
            "恢复有效帧后应保持 Running: " + poll_error);
    require(fc.last_accel().an_m_s2 > 5.0, "恢复锁定后轴向加速度应平滑回升至约 6.0 m/s²");

    // 继续断帧超过 seeker_timeout_s（0.40 s），验证最终进入 SeekerTimeout 失败并清理 Offboard。
    require(wait_until([&]() {
                return controller.poll(poll_error) == plane::task::OnboardTerminalController::Status::Failure;
            }, 1500ms),
            "持续断帧超 seeker_timeout_s 应触发失败");
    require(poll_error.find("SeekerTimeout") != std::string::npos, "失败原因应含 SeekerTimeout: " + poll_error);
    require(fc.clear_offboard_calls.load() >= 1, "SeekerTimeout 退出应调用 clear_offboard");
    controller.stop();
}

}  // namespace

int main() {
    spdlog::set_level(spdlog::level::warn);
    const auto temp_dir = std::filesystem::temp_directory_path() /
                          ("onboard_terminal_test_" + std::to_string(plane::core::now_ms()));
    std::filesystem::create_directories(temp_dir);

    test_seeker_type_mismatch_rejected(temp_dir);
    test_strapdown_standby_activate_and_timeout(temp_dir);
    test_strapdown_coast_on_brief_loss_and_recover(temp_dir);
    test_platform_strike_and_target_lost(temp_dir);
    test_platform_upward_mount_from_ini(temp_dir);
    test_platform_inertial_los_and_body_rate_isolation(temp_dir);
    test_body_rate_invalid_and_timeout(temp_dir);
    test_midcourse_terminal_full_handover(temp_dir);

    std::error_code ec;
    std::filesystem::remove_all(temp_dir, ec);
    std::printf("onboard_terminal_controller_test: 全部通过\n");
    return 0;
}

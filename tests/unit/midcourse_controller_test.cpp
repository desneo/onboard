#include "task/nodes/midcourse_controller.h"

#include <spdlog/spdlog.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "camera/camera_control_api.h"
#include "communication/communication_events.h"
#include "core/config.h"
#include "core/event_bus.h"
#include "flight_control/flight_control_api.h"
#include "state/state_store_api.h"
#include "target/target_store.h"

namespace {

std::int64_t test_now_ms = 1'000'000;

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

std::string default_seeker_ini_text() {
    return "[seeker]\n"
           "mount_yaw_deg = 0.0\n"
           "mount_pitch_deg = 90.0\n"
           "az_min_deg = -60.0\n"
           "az_max_deg = 60.0\n"
           "el_min_deg = -80.0\n"
           "el_max_deg = 30.0\n"
           "az_rate_max_deg_s = 60.0\n"
           "el_rate_max_deg_s = 60.0\n"
           "state_timeout_s = 0.1\n";
}

std::string make_midcourse_ini_text(const std::string& control_output_mode = "Velocity",
                                    const std::string& extra_overrides = {}) {
    return "[midcourse_algorithm]\n"
           "max_horizontal_speed_m_s = 20.0\n"
           "max_climb_speed_m_s = 5.0\n"
           "max_descent_speed_m_s = 5.0\n"
           "vehicle_mass_kg = 5.0\n"
           "max_thrust_n = 269.0\n"
           "cmd_accel_max_m_s2 = 5.0\n"
           "target_invalid_grace_s = 3.0\n"
           "control_output_mode = " +
           control_output_mode +
           "\n"
           "hover_brake_accel_m_s2 = 5.0\n"
           "yaw_mode = 1\n"
           "yaw_rate_max_deg_s = 30.0\n"
           "half_fov_deg = 15.0\n"
           "r_capture_min_m = 5.0\n"
           "r_capture_max_m = 200.0\n"
           "r_capture_nominal_m = 120.0\n"
           "capture_discount = 0.7\n"
           "sigma_dot_max_deg_s = 5.0\n"
           "speed_ratio = 1.0\n"
           "tol_pos_m = 20.0\n"
           "tol_vel_m = 5.0\n"
           "tol_accel_m_s2 = 5.0\n"
           "min_altitude_m = 30.0\n"
           "w_time = 10.0\n"
           "w_speed = 1.0\n"
           "w_accel = 1.0\n"
           "platform_direction_count = 0\n"
           "handover_terminal_weight = 1.0\n"
           "replan_period_s = 1.0\n"
           "replan_freeze_s = 0.5\n"
           "short_prediction_max_s = 20.0\n"
           "anchor_smooth_max_m = 15.0\n"
           "anchor_smooth_speed_k = 1.0\n"
           "track_gain_k = 0.5\n"
           "track_gain_d = 0.0\n"
           "track_max_corr = 10.0\n"
           "recovery_gain_k = 1.0\n"
           "recovery_margin_m = 2.0\n"
           "recovery_exit_hold_s = 0.5\n"
           "recovery_altitude_tolerance_m = 0.3\n"
           "recovery_vz_deadband_m_s = 0.2\n"
           "follow_gain_k = 0.1\n"
           "follow_ref_natural_freq = 0.5\n"
           "follow_ref_damping_ratio = 1.0\n"
           "follow_ref_max_accel_m_s2 = 5.0\n"
           "follow_ref_max_speed_m_s = 0.0\n"
           "enable_internal_terminal_confirmation = false\n"
           "confirm_boresight_deg = 5.0\n"
           "confirm_rate_deg_s = 5.0\n"
           "confirm_hold_s = 2.0\n"
           "handover_ready_hold_s = 1.0\n"
           "handover_ready_exit_scale = 1.1\n" +
           extra_overrides;
}

struct TempIniFiles {
    TempIniFiles() {
        char tmpl[] = "/tmp/plane-midcourse-ctrl-XXXXXX";
        char* created = mkdtemp(tmpl);
        require(created != nullptr, "创建中制导测试临时目录失败");
        dir = created;
        seeker_path = dir + "/aisheng-d75.ini";
        midcourse_path = dir + "/midcourse_algorithm.ini";
        write_seeker(default_seeker_ini_text());
        write_midcourse(make_midcourse_ini_text());
    }

    ~TempIniFiles() {
        std::error_code ec;
        std::filesystem::remove_all(dir, ec);
    }

    void write_seeker(const std::string& content) const {
        std::ofstream out(seeker_path);
        out << content;
        require(static_cast<bool>(out), "写入测试导引头 INI 失败");
    }

    void write_midcourse(const std::string& content) const {
        std::ofstream out(midcourse_path);
        out << content;
        require(static_cast<bool>(out), "写入测试中制导 INI 失败");
    }

    std::string dir;
    std::string seeker_path;
    std::string midcourse_path;
};

class FakeFlightControl final : public plane::flight_control::FlightControlApi {
   public:
    int attitude_calls = 0;
    int velocity_calls = 0;
    int clear_calls = 0;
    plane::flight_control::AttitudeSetpoint last_attitude;
    std::optional<plane::common::NedVelocity> last_velocity;

    bool arm(std::string&) override { return true; }
    bool disarm(std::string&) override { return true; }
    bool takeoff(float, std::string&) override { return true; }
    bool land(std::string&) override { return true; }
    bool return_to_launch(std::string&) override { return true; }
    bool hold(std::string&) override { return true; }
    bool stop_motor(std::string&) override { return true; }
    bool goto_waypoint(const plane::common::GeoPoint&, std::string&) override { return true; }
    bool execute_route(const std::vector<plane::common::GeoPoint>&, std::string&) override { return true; }
    bool set_ned_velocity(const plane::common::NedVelocity& value, std::string&) override {
        require(std::isfinite(value.north_m_s) && std::isfinite(value.east_m_s) && std::isfinite(value.down_m_s) &&
                    std::isfinite(value.yaw_deg),
                "中制导下发的速度和航向必须是有限数");
        last_velocity = value;
        ++velocity_calls;
        return true;
    }
    bool set_ned_velocity_acceleration(const plane::common::VelocityCommand&, double,
                                       std::string&) override {
        throw std::runtime_error("中制导速度控制不应下发加速度前馈");
    }
    bool set_attitude(const plane::flight_control::AttitudeSetpoint& value, std::string&) override {
        last_attitude = value;
        ++attitude_calls;
        return true;
    }
    bool get_cached_flight_control_params(plane::flight_control::FlightControlParams&, std::string& error) const override {
        error = "中制导算法不应读取飞控参数缓存";
        return false;
    }
    std::optional<plane::flight_control::TerminalGuidanceStatus> terminal_guidance_status() const override {
        return plane::flight_control::TerminalGuidanceStatus{
            false, 0, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now()};
    }
    void clear_offboard() override { ++clear_calls; }
    std::string link_state() const override { return "connected"; }
    plane::flight_control::FlightStatus flight_status() const override { return {}; }
};

class FakeStateStore final : public plane::state::StateStoreApi {
   public:
    plane::common::VehicleState value;

    plane::common::VehicleState own_state() const override { return value; }
    std::vector<plane::common::VehicleState> peer_states() const override { return {}; }
    bool peer_state(const std::string&, plane::common::VehicleState&) const override { return false; }
    plane::state::GcsLinkState gcs_link() const override { return {}; }
    void update_own_state(const plane::common::VehicleState& state) override { value = state; }
    void update_peer_state(const plane::common::VehicleState&) override {}
    void set_gcs_link_connected(bool) override {}
};

class FakeCamera final : public plane::camera::CameraControlApi {
   public:
    void submit_command(const plane::common::PodCommand&, std::chrono::steady_clock::time_point) override {}
    std::optional<plane::common::PodState> pod_state() const override { return std::nullopt; }
    std::optional<plane::camera::PodGimbalState> gimbal_state() const override { return state; }
    bool tracking_valid() const override { return tracking; }
    void begin_task_gimbal_control() override {
        ++begin_calls;
        task_gimbal_active = true;
    }
    bool set_task_gimbal_angles(std::optional<plane::camera::TaskGimbalAngles> angles) override {
        if (!task_gimbal_active) return false;
        ++gimbal_set_calls;
        last_angles = angles;
        return true;
    }
    void end_task_gimbal_control() override { task_gimbal_active = false; }
    void set_task_auto_lock_enabled(bool enabled) override {
        if (enabled) ++enable_calls;
    }

    int enable_calls = 0;
    int begin_calls = 0;
    int gimbal_set_calls = 0;
    bool task_gimbal_active = false;
    bool tracking = false;
    std::optional<plane::camera::TaskGimbalAngles> last_angles;
    std::optional<plane::camera::PodGimbalState> state =
        plane::camera::PodGimbalState{7.0, -12.0, 1.5, -2.5, 123456, std::nullopt, std::nullopt};
};

plane::common::GcsTarget target(const std::string& id, int index) {
    plane::common::GcsTarget result;
    result.trackId = id;
    result.timestamp_ms = 1'800'000'000'000LL + static_cast<std::int64_t>(index) * 1000;
    result.geoPos.latitude = 30.010 + 0.00001 * static_cast<double>(index);
    result.geoPos.longitude = 120.0;
    result.geoPos.altitude = 300.0F;
    return result;
}

struct TimeoutFixture {
    explicit TimeoutFixture(int target_history_size = 20)
        : store(events, config), controller(events, config, flight, state, store, camera) {
        test_now_ms = 1'000'000;
        config.bt_update_rate_hz = 20;
        config.pod_model = "aisheng-d75";
        config.seeker_config_file = ini_files.seeker_path;
        config.midcourse_config_file = ini_files.midcourse_path;
        config.midcourse_target_history_size = target_history_size;
        config.midcourse_target_timeout_ms = 5000;
        state.value.geoPos = target("", 0).geoPos;
        state.value.startPos = state.value.geoPos;
        state.value.yaw_deg = 42.0F;
        require(store.start(), "超时场景目标存储启动失败");
        controller.start();
    }

    ~TimeoutFixture() {
        controller.stop();
        store.stop();
    }

    void seed(int count = 20) {
        for (int index = 0; index < count; ++index) send("target", index);
    }

    void send(const std::string& id, int index) {
        events.publish(plane::communication::events::kGcsTargetReceived, target(id, index));
    }

    void begin(const std::string& id, std::uint64_t target_history_start_revision) {
        error.clear();
        require(controller.begin(id, target_history_start_revision, error),
                "超时场景会话启动失败: " + error);
    }

    void begin(const std::string& id) { begin(id, store.gcs_target_revision()); }

    void running() {
        error.clear();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "目标尚未超时，应保持运行: " + error);
    }

    void timed_out(const std::string& reason, int threshold) {
        error.clear();
        const int before = flight.velocity_calls + flight.attitude_calls;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Failure &&
                    error.find("中制导目标雷达信息超时:") == 0 && error.find(reason) != std::string::npos &&
                    error.find("target_timeout_ms=" + std::to_string(threshold)) != std::string::npos,
                "应返回含原因及生效阈值的雷达超时: " + error);
        require(flight.velocity_calls + flight.attitude_calls == before, "超时 tick 不得下发控制");
    }

    TempIniFiles ini_files;
    plane::core::EventBus events;
    plane::core::AppConfig config;
    FakeFlightControl flight;
    FakeStateStore state;
    plane::target::TargetStore store;
    FakeCamera camera;
    plane::task::MidcourseController controller;
    std::string error;
};

void test_target_timeout_boundaries_and_restart() {
    for (const std::string id : {"target", ""}) {
        TimeoutFixture fixture;
        fixture.begin(id);
        fixture.running();
        test_now_ms += 4999;
        fixture.running();
        ++test_now_ms;
        fixture.running();
        ++test_now_ms;
        fixture.timed_out("本次会话从未收到", 5000);
        require(fixture.error.find("未更新时长=5001毫秒") != std::string::npos &&
                    fixture.error.find("trackId=" + (id.empty() ? std::string("<自动>") : id)) != std::string::npos,
                "本次会话从未收到场景应保留目标和真实等待时长");
        fixture.controller.stop();
        fixture.begin(id);
        fixture.running();
        require(fixture.flight.velocity_calls == 0 && fixture.flight.attitude_calls == 0,
                "没有初始化历史不得启动 Offboard");
    }
}

void test_new_session_ignores_cached_history() {
    for (const std::string id : {"target", ""}) {
        TimeoutFixture fixture;
        fixture.seed();
        test_now_ms += 5001;
        fixture.begin(id);
        fixture.running();
        require(fixture.flight.velocity_calls == 0 && fixture.flight.attitude_calls == 0,
                "任务前缓存不得初始化新会话或下发控制");
        test_now_ms += 5000;
        fixture.running();
        ++test_now_ms;
        fixture.timed_out("本次会话从未收到", 5000);
        require(fixture.error.find("trackId=target") != std::string::npos,
                "自动和指定模式均应独立监测本次会话目标");
        fixture.controller.stop();

        fixture.begin(id);
        for (int index = 20; index < 39; ++index) fixture.send("target", index);
        fixture.running();
        require(fixture.flight.velocity_calls == 0 && fixture.flight.attitude_calls == 0,
                "本次会话不足 20 帧时不得复用任务前缓存初始化");
        fixture.send("target", 39);
        fixture.running();
        require(fixture.flight.velocity_calls == 1,
                "新会话收到 20 帧有效更新后应使用本次会话历史初始化");
    }
}

void test_task_history_accumulates_before_midcourse() {
    for (const std::string id : {"target", ""}) {
        TimeoutFixture fixture;
        const auto task_start_revision = fixture.store.gcs_target_revision();
        for (int index = 0; index < 19; ++index) fixture.send("target", index);
        test_now_ms += 40000;
        fixture.send("target", 19);

        fixture.begin(id, task_start_revision);
        fixture.running();
        require(fixture.flight.velocity_calls == 1,
                "反无任务启动后、进入 Midcourse 前收齐的 20 帧应立即初始化并下发控制");
    }

    {
        TimeoutFixture fixture;
        const auto task_start_revision = fixture.store.gcs_target_revision();
        fixture.seed(10);
        fixture.begin("target", task_start_revision);
        fixture.running();
        require(fixture.flight.velocity_calls == 0, "进入 Midcourse 时任务内历史不足不得提前初始化");
        for (int index = 10; index < 20; ++index) fixture.send("target", index);
        fixture.running();
        require(fixture.flight.velocity_calls == 1, "进入 Midcourse 后应继续累计本次任务的剩余历史");
    }

    {
        TimeoutFixture fixture;
        const auto task_start_revision = fixture.store.gcs_target_revision();
        fixture.seed();
        test_now_ms += 5001;
        fixture.begin("target", task_start_revision);
        fixture.timed_out("目标更新中断", 5000);
        require(fixture.flight.velocity_calls == 0,
                "进入 Midcourse 时任务内历史已经过期，不得初始化或下发控制");
    }
    {
        TimeoutFixture fixture;
        // 任务前存在其他旧航迹缓存与同航迹旧缓存时，随任务预置 20 帧应立即可用且自动锁定不误判。
        fixture.send("old-other-track", 0);
        fixture.send("target", 19);
        std::vector<plane::common::GcsTarget> seeded;
        for (int index = 0; index < 20; ++index) seeded.push_back(target("target", index));
        const auto start_rev = fixture.store.prepare_task_targets("", seeded);
        fixture.begin("", start_rev);
        fixture.running();
        require(fixture.flight.velocity_calls == 1,
                "预置 20 帧历史在自动锁定且存在任务前旧航迹时应首拍立即初始化并下发控制");
        fixture.send("target", 20);
        fixture.running();
        require(fixture.flight.velocity_calls == 2, "预置 20 帧初始化后第 21 帧实时量测应继续推进控制");
    }

    {
        TimeoutFixture fixture;
        std::vector<plane::common::GcsTarget> partial;
        for (int index = 0; index < 8; ++index) partial.push_back(target("target", index));
        const auto start_rev = fixture.store.prepare_task_targets("target", partial);
        fixture.begin("target", start_rev);
        fixture.running();
        require(fixture.flight.velocity_calls == 0, "预置历史不足 target_history_size 时不得提前初始化");
        for (int index = 8; index < 20; ++index) fixture.send("target", index);
        fixture.running();
        require(fixture.flight.velocity_calls == 1, "预置 8 帧补齐剩余 12 帧实时数据后应立即初始化并下发控制");
    }
}

void test_history_wait_uses_last_reception() {
    TimeoutFixture fixture;
    fixture.seed(3);
    fixture.begin("target");
    fixture.running();
    test_now_ms += 4000;
    fixture.send("target", 3);
    test_now_ms += 5000;
    fixture.running();
    ++test_now_ms;
    fixture.timed_out("目标更新中断", 5000);
    require(fixture.flight.velocity_calls == 0, "不足 20 帧时不得下发控制");
}

void test_configured_history_size() {
    TimeoutFixture fixture(30);
    fixture.begin("target");
    for (int index = 0; index < 29; ++index) fixture.send("target", index);
    fixture.running();
    require(fixture.flight.velocity_calls == 0 && fixture.flight.attitude_calls == 0,
            "target_history_size=30 时收到 29 帧不得初始化或下发控制");
    fixture.send("target", 29);
    fixture.running();
    require(fixture.flight.velocity_calls == 1, "target_history_size=30 时第 30 帧应完成初始化并下发控制");
    fixture.send("target", 30);
    fixture.running();
    require(fixture.flight.velocity_calls == 2, "target_history_size=30 时第 31 帧应完成首次增量更新");
}

void test_only_accepted_current_target_refreshes_timeout() {
    TimeoutFixture fixture;
    fixture.config.midcourse_target_timeout_ms = 700;
    fixture.seed();
    fixture.begin("target");
    for (int index = 20; index < 40; ++index) fixture.send("target", index);
    fixture.running();
    test_now_ms += 599;
    fixture.send("target", 40);
    fixture.running();
    const auto last_received = test_now_ms;
    test_now_ms += 600;
    fixture.running();
    fixture.send("other", 0);
    fixture.send("target", 40);
    fixture.send("target", 39);
    fixture.send("", 21);
    auto invalid = target("target", 41);
    invalid.timestamp_ms = 0;
    fixture.events.publish(plane::communication::events::kGcsTargetReceived, invalid);
    require(fixture.store.gcs_target_last_received_ms("target") == last_received,
            "其他航迹、重复、乱序和非法帧不得刷新目标接收时间");
    test_now_ms += 100;
    fixture.running();
    ++test_now_ms;
    fixture.timed_out("目标更新中断", 700);
}

void test_independent_initialization_timeout_and_invalid_config() {
    TimeoutFixture fixture;
    fixture.config.midcourse_init_timeout_ms = 200;
    fixture.config.midcourse_target_history_size = 30;
    fixture.config.midcourse_target_timeout_ms = 100;
    fixture.seed(1);
    fixture.begin("target");
    fixture.running();
    for (int index = 1; index <= 3; ++index) {
        test_now_ms += 60;
        fixture.send("target", index);
        fixture.running();
    }
    test_now_ms += 21;
    require(fixture.controller.tick(fixture.error) == plane::task::MidcourseController::TickResult::Failure &&
                fixture.error == "等待中制导 30 帧雷达历史超时，当前 3/30",
            "持续有更新但历史不足仍须遵守独立初始化超时: " + fixture.error);
    fixture.controller.stop();
    for (const int invalid : {0, -1}) {
        fixture.config.midcourse_target_timeout_ms = invalid;
        require(!fixture.controller.begin("target", fixture.store.gcs_target_revision(), fixture.error) &&
                    fixture.error.find("target_timeout_ms 必须为正整数") != std::string::npos,
                "直接构造非法 AppConfig 时不得启动会话");
    }
    fixture.config.midcourse_target_timeout_ms = 100;
    for (const int invalid : {4, 31}) {
        fixture.config.midcourse_target_history_size = invalid;
        require(!fixture.controller.begin("target", fixture.store.gcs_target_revision(), fixture.error) &&
                    fixture.error.find("target_history_size 必须为 5 到 30 的整数") != std::string::npos,
                "直接构造越界 target_history_size 时不得启动会话");
    }
}

}  // namespace

namespace plane::core {
std::int64_t now_ms() { return test_now_ms; }
}  // namespace plane::core

int main() {
    static_assert(static_cast<std::uint8_t>(plane::algorithm::MidcoursePlanFail::TrajectoryEndpointSpeed) >
                      static_cast<std::uint8_t>(plane::algorithm::MidcoursePlanFail::HandoverGimbalRate),
                  "MidcoursePlanFail 新增枚举项应追加在末尾");
    static_assert(static_cast<std::uint8_t>(plane::algorithm::MidcoursePlanFail::TrajectoryAccelInsufficient) >
                          static_cast<std::uint8_t>(plane::algorithm::MidcoursePlanFail::TrajectoryEndpointSpeed) &&
                      static_cast<std::uint8_t>(plane::algorithm::MidcoursePlanFail::TrajectoryProfileStall) >
                          static_cast<std::uint8_t>(plane::algorithm::MidcoursePlanFail::TrajectoryAccelInsufficient),
                  "MidcoursePlanFail 新增剖面失败枚举项应追加在末尾");
    try {
        test_target_timeout_boundaries_and_restart();
        test_new_session_ignores_cached_history();
        test_task_history_accumulates_before_midcourse();
        test_history_wait_uses_last_reception();
        test_configured_history_size();
        test_only_accepted_current_target_refreshes_timeout();
        test_independent_initialization_timeout_and_invalid_config();
        test_now_ms = 1'000'000;
        TempIniFiles ini_files;
        plane::core::EventBus events;
        plane::core::AppConfig config;
        config.bt_update_rate_hz = 20;
        config.pod_model = "aisheng-d75";
        config.seeker_config_file = ini_files.seeker_path;
        config.midcourse_config_file = ini_files.midcourse_path;
        config.midcourse_init_timeout_ms = 30000;
        config.midcourse_target_history_size = 20;
        config.midcourse_target_timeout_ms = 5000;
        FakeFlightControl flight;
        FakeStateStore state;
        state.value.geoPos.latitude = 30.0;
        state.value.geoPos.longitude = 120.0;
        state.value.geoPos.altitude = 100.0F;
        state.value.startPos = state.value.geoPos;
        state.value.startPos.altitude = 0.0F;
        state.value.yaw_deg = 42.0F;
        plane::target::TargetStore store(events, config);
        require(store.start(), "目标存储启动失败");
        FakeCamera camera;
        plane::task::MidcourseController controller(events, config, flight, state, store, camera);
        controller.start();

        std::string error;
        config.pod_model = "unknown";
        require(controller.begin("", store.gcs_target_revision(), error), "未知吊舱型号场景未启动");
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Failure &&
                    error == "无法根据 pod_model 设置中制导导引头类型: pod_model=unknown",
                "未知吊舱型号不得启动中制导算法: " + error);
        controller.stop();
        config.pod_model = "aisheng-d75";

        // 非法导引头 INI 应在无目标历史的首拍立即由 initSeekerFromIni 拦截失败。
        std::string invalid_seeker = default_seeker_ini_text();
        invalid_seeker.replace(invalid_seeker.find("state_timeout_s = 0.1"),
                               std::string("state_timeout_s = 0.1").size(), "state_timeout_s = 0.0");
        ini_files.write_seeker(invalid_seeker);
        require(controller.begin("", store.gcs_target_revision(), error), "非法导引头配置场景未启动");
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Failure &&
                    error.rfind("中制导 initSeekerFromIni 失败: ", 0) == 0 &&
                    error.find("state_timeout_s") != std::string::npos,
                "非法导引头 INI 应在等待目标历史前立即失败: " + error);
        controller.stop();
        ini_files.write_seeker(default_seeker_ini_text());

        for (int index = 0; index < 20; ++index) {
            events.publish(plane::communication::events::kGcsTargetReceived, target("target", index));
        }
        require(controller.begin("target", store.gcs_target_revision(), error), "中制导会话启动失败");
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "等待本次会话 20 帧失败: " + error);
        require(flight.velocity_calls == 0 && flight.attitude_calls == 0,
                "会话启动前缓存不得初始化算法或下发控制");
        for (int index = 20; index < 40; ++index) {
            events.publish(plane::communication::events::kGcsTargetReceived, target("target", index));
        }
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "使用本次会话 20 帧初始化失败: " + error);
        require(flight.velocity_calls == 1, "初始化后应下发首个纯速度指令");
        require(camera.begin_calls == 1 && camera.gimbal_set_calls == 1 && camera.last_angles &&
                    std::isfinite(camera.last_angles->yaw_deg) && std::isfinite(camera.last_angles->pitch_deg),
                "真实中制导 SO 未逐 tick 生成有限的两轴吊舱角度");
        const double max_first_step_deg = 30.0 * config.bt_tick_period_s();
        require(flight.last_velocity && std::isfinite(flight.last_velocity->yaw_deg) &&
                    std::abs(std::remainder(flight.last_velocity->yaw_deg - 42.0, 360.0)) <=
                        max_first_step_deg + 1e-6,
                "中制导航向首拍未从实际 yaw_rad 按配置速率限幅");

        events.publish(plane::communication::events::kGcsTargetReceived, target("target", 40));
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "第 21 帧更新失败: " + error);
        require(flight.velocity_calls == 2, "第 21 帧后未继续下发 NED 速度");

        // 真实算法库在导引头有效跟踪暂停数拍、丢目标恢复后，仍应正常生成有限的云台角度。
        camera.tracking = true;
        for (int step = 0; step < 3; ++step) {
            camera.state->timestamp_ms += 50;
            require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                        !camera.last_angles.has_value(),
                    "真实中制导 SO 在有效跟踪状态下未暂停下发任务角度: " + error);
        }
        camera.tracking = false;
        camera.state->timestamp_ms += 50;
        const int set_calls_before_resume = camera.gimbal_set_calls;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    camera.gimbal_set_calls == set_calls_before_resume + 1 && camera.last_angles &&
                    std::isfinite(camera.last_angles->yaw_deg) && std::isfinite(camera.last_angles->pitch_deg),
                "真实中制导 SO 丢目标恢复后未重新生成有限的两轴吊舱角度: " + error);
        require(flight.velocity_calls == 6, "云台暂停与恢复期间未持续下发 NED 速度");

        for (int tick = 0; tick < 65; ++tick) {
            test_now_ms += 50;
            require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                    "雷达中断超过 3 秒后任务不应失败: " + error);
        }
        require(flight.velocity_calls == 71, "雷达中断期间未逐 tick 执行规划和 NED 速度");

        controller.stop();
        ini_files.write_midcourse(make_midcourse_ini_text("Attitude"));
        require(controller.begin("target", store.gcs_target_revision(), error), "重复会话启动失败");
        for (int index = 41; index < 61; ++index) {
            events.publish(plane::communication::events::kGcsTargetReceived, target("target", index));
        }
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "重复会话未从本次新收 20 帧重新初始化: " + error);
        require(flight.attitude_calls == 1 && flight.velocity_calls == 71, "姿态档未下发姿态指令");
        double norm_squared = 0.0;
        for (double value : flight.last_attitude.quat_body_to_ned) norm_squared += value * value;
        require(std::abs(norm_squared - 1.0) < 1e-6 && std::isfinite(flight.last_attitude.thrust_normalized),
                "姿态档输出的四元数或推力无效");
        controller.stop();

        // 非法中制导算法 INI 参数由 initFromIni 拒绝，且不得下发 Offboard 指令。
        std::string invalid_capture_ini = make_midcourse_ini_text("Velocity");
        invalid_capture_ini.replace(invalid_capture_ini.find("r_capture_max_m = 200.0"),
                                    std::string("r_capture_max_m = 200.0").size(), "r_capture_max_m = 5.0");
        ini_files.write_midcourse(invalid_capture_ini);
        require(controller.begin("bad-config-target", store.gcs_target_revision(), error), "非法捕获窗口场景未启动");
        for (int index = 0; index < 20; ++index) {
            events.publish(plane::communication::events::kGcsTargetReceived, target("bad-config-target", index));
        }
        error.clear();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Failure &&
                    error.rfind("中制导 initFromIni 失败: ", 0) == 0 &&
                    error.find("r_capture 窗口非法") != std::string::npos,
                "非法捕获窗口应由 initFromIni 拒绝并终止中制导: " + error);
        require(flight.velocity_calls == 71 && flight.attitude_calls == 1,
                "中制导算法 INI 校验失败后仍下发了 Offboard 指令");
        controller.stop();

        ini_files.write_midcourse(make_midcourse_ini_text("Velocity"));
        // 1) TargetStore 入库入口必须过滤非有限坐标，仅留 19 帧合法历史，不污染目标存储也不误发 Offboard。
        require(controller.begin("bad-init-target", store.gcs_target_revision(), error),
                "非法初始化量测场景未启动");
        for (int index = 0; index < 20; ++index) {
            auto init_measurement = target("bad-init-target", index);
            if (index == 19) init_measurement.geoPos.latitude = std::numeric_limits<double>::quiet_NaN();
            events.publish(plane::communication::events::kGcsTargetReceived, init_measurement);
        }
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "TargetStore 过滤非有限坐标后应停留在等待补齐历史阶段: " + error);
        require(flight.velocity_calls == 71 && flight.attitude_calls == 1,
                "TargetStore 过滤后仍下发了 Offboard 指令");
        controller.stop();

        // 2) 直接通过 TargetStoreApi 替身向 MidcourseController 注入非法历史，验证 initFromIni 拒绝并终止中制导。
        struct BadHistoryTargetStore final : public plane::target::TargetStoreApi {
            std::vector<plane::common::GcsTarget> frames;
            std::vector<plane::common::GcsTarget> gcs_targets() const override {
                return frames.empty() ? std::vector<plane::common::GcsTarget>{}
                                      : std::vector<plane::common::GcsTarget>{frames.back()};
            }
            bool gcs_target(const std::string& id, plane::common::GcsTarget& out) const override {
                if (frames.empty() || frames.back().trackId != id) return false;
                out = frames.back();
                return true;
            }
            std::vector<plane::common::GcsTarget> gcs_target_history(const std::string&) const override {
                return frames;
            }
            std::optional<std::int64_t> gcs_target_last_received_ms(const std::string&) const override {
                return plane::core::now_ms();
            }
            std::uint64_t gcs_target_revision() const override { return 0; }
            plane::target::GcsTargetUpdates gcs_target_updates_after(const std::string&,
                                                                     std::uint64_t) const override {
                return {frames, plane::core::now_ms()};
            }
            std::uint64_t prepare_task_targets(const std::string&, const std::vector<plane::common::GcsTarget>&,
                                               std::optional<std::uint64_t>) override {
                return 0;
            }
            void set_required_gcs_target(std::optional<std::string>) override {}
            void lock_required_gcs_target(const std::string&) override {}
        } bad_history_store;
        for (int index = 0; index < 20; ++index) {
            auto init_measurement = target("bad-init-direct", index);
            if (index == 19) init_measurement.geoPos.latitude = std::numeric_limits<double>::quiet_NaN();
            bad_history_store.frames.push_back(init_measurement);
        }
        plane::task::MidcourseController bad_history_controller(events, config, flight, state, bad_history_store,
                                                                camera);
        require(bad_history_controller.begin("bad-init-direct", 0, error), "非法直接历史场景未启动");
        require(bad_history_controller.tick(error) == plane::task::MidcourseController::TickResult::Failure &&
                    error.rfind("中制导 initFromIni 失败: ", 0) == 0,
                "MidcourseAlgorithm::initFromIni 拒绝非法历史时应终止中制导: " + error);
        require(flight.velocity_calls == 71 && flight.attitude_calls == 1,
                "算法初始化失败后仍下发了 Offboard 指令");
        bad_history_controller.shutdown();

        state.value.yaw_deg = std::numeric_limits<float>::quiet_NaN();
        require(controller.begin("target", store.gcs_target_revision(), error), "非法航向场景未启动");
        for (int index = 61; index < 81; ++index) {
            events.publish(plane::communication::events::kGcsTargetReceived, target("target", index));
        }
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Failure &&
                    error == "中制导本机实际航向 yaw_deg 必须为有限数",
                "非有限实际航向应终止中制导: " + error);
        require(flight.velocity_calls == 71 && flight.attitude_calls == 1,
                "航向校验失败后仍下发了 Offboard 指令");
        controller.stop();
        state.value.yaw_deg = 42.0F;
        ini_files.write_midcourse(make_midcourse_ini_text("VelocityAcceleration"));

        require(controller.begin("bad-target", store.gcs_target_revision(), error, std::nullopt, 1, "task-real-alg"),
                "非法增量量测场景未启动");
        for (int index = 0; index < 20; ++index) {
            events.publish(plane::communication::events::kGcsTargetReceived, target("bad-target", index));
        }
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "非法增量量测场景初始化失败: " + error);
        const auto telemetry_snapshot = controller.latest_state();
        require(telemetry_snapshot.has_value() && telemetry_snapshot->taskId == "task-real-alg" &&
                    telemetry_snapshot->seq > 0 && !telemetry_snapshot->phase.empty() &&
                    !telemetry_snapshot->trajectory_kind.empty() &&
                    telemetry_snapshot->trajectory_point_count == telemetry_snapshot->trajectory_points.size() &&
                    telemetry_snapshot->trajectory_point_count <= plane::algorithm::kMidcourseTrajectoryMaxPoints,
                "真实算法库 update 后应生成合法 MidcourseState 快照");
        auto bad_measurement = target("bad-target", 20);
        bad_measurement.geoPos.latitude = std::numeric_limits<double>::quiet_NaN();
        events.publish(plane::communication::events::kGcsTargetReceived, bad_measurement);
        const int velocity_calls_before_bad_measurement = flight.velocity_calls;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Failure &&
                    error.rfind("中制导 updateTarget 失败: ", 0) == 0,
                "updateTarget 拒绝非法量测时应终止中制导: " + error);
        require(!controller.latest_state().has_value(), "中制导失败后应立即清空 MidcourseState 快照");
        require(flight.velocity_calls == velocity_calls_before_bad_measurement + 1,
                "新量测应在本 tick 控制下发后处理并从下一 tick 生效");
        controller.stop();
        require(!controller.latest_state().has_value(), "中制导停止后 MidcourseState 快照必须为空");
    } catch (const std::exception& exception) {
        SPDLOG_ERROR("中制导控制器测试失败: {}", exception.what());
        return 1;
    }
    return 0;
}

#include <spdlog/sinks/base_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "camera/camera_control_api.h"
#include "communication/communication_events.h"
#include "target/target_store.h"
#include "task/nodes/midcourse_controller.h"

namespace {

std::int64_t test_now_ms = 1'000'000;
constexpr double kTestPi = 3.14159265358979323846;
constexpr double kTestRadToDeg = 180.0 / kTestPi;

struct AlgorithmCalls {
    int init = 0;
    int update = 0;
    int update_gimbal = 0;
    int update_target = 0;
    int get_telemetry = 0;
    bool fail_update = false;
    bool fail_update_gimbal = false;
    bool invalid_gimbal_output = false;
    bool fail_get_telemetry = false;
    bool omit_yaw = false;
    bool following = false;
    bool handover_ready = false;
    plane::algorithm::TwoAxisGimbalControlMode gimbal_mode =
        plane::algorithm::TwoAxisGimbalControlMode::AngleTrack;
    std::optional<plane::algorithm::MidcourseVehicleState> last_gimbal_vehicle;
    std::optional<plane::algorithm::TwoAxisGimbalState> last_gimbal_state;
    std::optional<plane::algorithm::TwoAxisGimbalConfig> last_init_gimbal;
    std::int64_t init_advance_ms = 0;
    std::int64_t update_advance_ms = 0;
} algorithm_calls;

void require(bool condition, const std::string& detail) {
    if (!condition) throw std::runtime_error(detail);
}

struct Entry {
    std::string text;
    spdlog::level::level_enum level;
    std::int64_t time_ms;
};

class CaptureSink final : public spdlog::sinks::base_sink<std::mutex> {
   public:
    std::vector<Entry> matching(const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<Entry> result;
        for (const auto& entry : entries_) {
            if (entry.text.find(text) != std::string::npos) result.push_back(entry);
        }
        return result;
    }

    std::vector<Entry> entries() {
        std::lock_guard<std::mutex> lock(mutex_);
        return entries_;
    }

   protected:
    void sink_it_(const spdlog::details::log_msg& message) override {
        entries_.push_back({std::string(message.payload.data(), message.payload.size()), message.level, test_now_ms});
    }
    void flush_() override {}

   private:
    std::vector<Entry> entries_;
};

class FakeFlightControl final : public plane::flight_control::FlightControlApi {
   public:
    int velocity_calls = 0;
    int attitude_calls = 0;
    int release_calls = 0;
    int start_terminal_calls = 0;
    bool fail_setpoint = false;
    bool record_terminal_status = false;
    std::uint64_t last_start_link_generation = 0;
    mutable std::vector<std::string> operations;
    std::optional<plane::flight_control::TerminalGuidanceStatus> terminal_status;
    bool arm(std::string&) override { return true; }
    bool disarm(std::string&) override { return true; }
    bool takeoff(float, std::string&) override { return true; }
    bool land(std::string&) override { return true; }
    bool return_to_launch(std::string&) override { return true; }
    bool hold(std::string&) override { return true; }
    bool stop_motor(std::string&) override { return true; }
    bool goto_waypoint(const plane::model::GeoPoint&, std::string&) override { return true; }
    bool execute_route(const std::vector<plane::model::GeoPoint>&, std::string&) override { return true; }
    std::optional<plane::model::NedVelocity> last_velocity;
    bool set_ned_velocity(const plane::model::NedVelocity& velocity, std::string& error) override {
        last_velocity = velocity;
        ++velocity_calls;
        operations.emplace_back("setpoint");
        if (fail_setpoint) {
            error = "测试注入的设定值错误";
            return false;
        }
        return true;
    }
    bool set_ned_velocity_acceleration(const plane::algorithm::VelocityAccelerationCommand&, double,
                                       std::string&) override {
        throw std::runtime_error("中制导速度控制不应下发加速度前馈");
    }
    bool set_attitude(const plane::flight_control::AttitudeSetpoint&, std::string& error) override {
        ++attitude_calls;
        operations.emplace_back("setpoint");
        if (fail_setpoint) {
            error = "测试注入的设定值错误";
            return false;
        }
        return true;
    }
    bool get_cached_flight_control_params(plane::flight_control::FlightControlParams&, std::string&) const override {
        return false;
    }
    std::optional<plane::flight_control::TerminalGuidanceStatus> terminal_guidance_status() const override {
        if (record_terminal_status) operations.emplace_back("terminal_status");
        return terminal_status;
    }
    bool start_terminal_guidance(std::uint64_t expected_link_generation, std::string&) override {
        ++start_terminal_calls;
        last_start_link_generation = expected_link_generation;
        operations.emplace_back("start");
        return true;
    }
    void release_offboard_setpoints() override {
        ++release_calls;
        operations.emplace_back("release");
    }
    void clear_offboard() override {}
    std::string link_state() const override { return "connected"; }
    plane::flight_control::FlightStatus flight_status() const override { return {}; }
};

class FakeCamera final : public plane::camera::CameraControlApi {
   public:
    explicit FakeCamera(std::vector<std::string>& operations) : operations_(operations) {}

    void submit_command(const plane::model::PodCommand&, std::chrono::steady_clock::time_point) override {}
    std::optional<plane::model::PodState> pod_state() const override { return std::nullopt; }
    std::optional<plane::camera::PodGimbalState> gimbal_state() const override { return state; }
    bool tracking_valid() const override { return tracking; }
    void begin_task_gimbal_control() override {
        ++begin_calls;
        task_gimbal_active = true;
        allow_task_gimbal = true;
    }
    bool set_task_gimbal_angles(std::optional<plane::camera::TaskGimbalAngles> value) override {
        ++gimbal_set_calls;
        if (!task_gimbal_active || !allow_task_gimbal) return false;
        last_angles = value;
        return true;
    }
    void end_task_gimbal_control() override {
        if (task_gimbal_active) ++end_calls;
        task_gimbal_active = false;
        last_angles.reset();
    }
    void set_task_auto_lock_enabled(bool enabled) override {
        operations_.emplace_back(enabled ? "auto_lock_on" : "auto_lock_off");
        if (enabled) ++enable_calls;
    }

    int enable_calls = 0;
    int begin_calls = 0;
    int end_calls = 0;
    int gimbal_set_calls = 0;
    bool task_gimbal_active = false;
    bool allow_task_gimbal = true;
    bool tracking = false;
    std::optional<plane::camera::TaskGimbalAngles> last_angles;
    std::optional<plane::camera::PodGimbalState> state =
        plane::camera::PodGimbalState{15.0, -10.0, 2.0, -4.0, 123456};

   private:
    std::vector<std::string>& operations_;
};

class FakeStateStore final : public plane::state::StateStoreApi {
   public:
    plane::model::VehicleState value;
    plane::model::VehicleState own_state() const override { return value; }
    std::vector<plane::model::VehicleState> peer_states() const override { return {}; }
    bool peer_state(const std::string&, plane::model::VehicleState&) const override { return false; }
    plane::state::GcsLinkState gcs_link() const override { return {}; }
    void update_own_state(const plane::model::VehicleState& state) override { value = state; }
    void update_peer_state(const plane::model::VehicleState&) override {}
    void set_gcs_link_connected(bool) override {}
};

plane::model::GcsTarget target(int index) {
    plane::model::GcsTarget value;
    value.trackId = "log-target";
    value.timestamp_ms = 1'800'000'000'000LL + index * 1000LL;
    value.geoPos.latitude = 30.0 + index * 0.00001;
    value.geoPos.longitude = 120.0;
    value.geoPos.height = 20.0F;
    value.geoPos.altitude = 300.0F;
    return value;
}

void require_fields(const std::string& text, const std::vector<std::string>& fields) {
    for (const auto& field : fields) {
        require(text.find(field) != std::string::npos, "算法日志缺少字段或期望值: " + field);
    }
}

void require_update_pairs(CaptureSink& sink, const std::vector<std::int64_t>& times) {
    const auto entries = sink.matching("MidcourseAlgorithm::update ");
    require(entries.size() == times.size() * 2, "update 输入输出日志数量不符合降频预期");
    for (std::size_t index = 0; index < times.size(); ++index) {
        const auto& input = entries[index * 2];
        const auto& output = entries[index * 2 + 1];
        require(input.text.find("::update 输入:") != std::string::npos &&
                    output.text.find("::update 输出:") != std::string::npos,
                "update 输入输出日志未按调用成对记录");
        require(input.time_ms == times[index] && output.time_ms == times[index],
                "update 日志未在预期的单调时间输出");
        require(input.level == spdlog::level::info && output.level == spdlog::level::info,
                "update 输入输出必须保留 info 级别");
    }
}

void require_handover_prompts(CaptureSink& sink) {
    const auto entries = sink.entries();
    std::size_t output_count = 0;
    std::size_t prompt_count = 0;
    std::string active_signal = "handover_ready";
    for (std::size_t index = 0; index < entries.size(); ++index) {
        const auto& entry = entries[index];
        if (entry.text.find("中制导会话启动:") != std::string::npos) {
            if (entry.text.find("handover_signal=following") != std::string::npos) {
                active_signal = "following";
            } else {
                require(entry.text.find("handover_signal=handover_ready") != std::string::npos,
                        "中制导会话启动日志缺少 handover_signal 字段: " + entry.text);
                active_signal = "handover_ready";
            }
        }
        const std::string expected_field = active_signal + "=true";
        const std::string expected_prompt = "中制导已具备交接: handover_signal=" + active_signal;
        const bool ready_output = entry.text.find("MidcourseAlgorithm::update 输出:") != std::string::npos &&
                                  entry.text.find("返回值=true") != std::string::npos &&
                                  entry.text.find(expected_field) != std::string::npos;
        if (ready_output) {
            ++output_count;
            require(index + 1 < entries.size() && entries[index + 1].text == expected_prompt,
                    expected_field + " 的 update 输出下一行未记录预期交接提示: " + expected_prompt);
        }
        if (entry.text.rfind("中制导已具备交接", 0) == 0) {
            ++prompt_count;
            require(entry.text == expected_prompt,
                    "交接提示未记录当前 handover_signal，实际: " + entry.text + "，期望: " + expected_prompt);
            require(index > 0 && entries[index - 1].text.find("MidcourseAlgorithm::update 输出:") != std::string::npos &&
                        entries[index - 1].text.find("返回值=true") != std::string::npos &&
                        entries[index - 1].text.find(expected_field) != std::string::npos,
                    "交接提示未紧跟在 " + expected_field + " 的 update 输出之后");
        }
    }
    require(prompt_count == output_count, "交接提示数量与满足条件的 update 输出数量不一致");
}

}  // namespace

namespace plane::core {
std::int64_t now_ms() { return test_now_ms; }
}  // namespace plane::core

namespace plane::algorithm {

// 仅在本测试目标内替代算法门面，精确控制失败时机并统计每次调用。
struct MidcourseAlgorithm::Impl {
    MidcourseControlMode mode = MidcourseControlMode::VelocityAcceleration;
};

MidcourseAlgorithm::MidcourseAlgorithm() : impl_(std::make_unique<Impl>()) {}
MidcourseAlgorithm::~MidcourseAlgorithm() = default;
MidcourseAlgorithm::MidcourseAlgorithm(MidcourseAlgorithm&&) noexcept = default;
MidcourseAlgorithm& MidcourseAlgorithm::operator=(MidcourseAlgorithm&&) noexcept = default;

bool MidcourseAlgorithm::init(const std::vector<TargetMeasurement>& history, const plane::model::GeoPoint&,
                             const MidCourseConfig& config, std::string& error) {
    require(history.size() == 20, "日志测试初始化未获得完整 20 帧历史");
    ++algorithm_calls.init;
    impl_->mode = config.control_output_mode;
    algorithm_calls.last_init_gimbal = config.gimbal;
    test_now_ms += algorithm_calls.init_advance_ms;
    error.clear();
    return true;
}

bool MidcourseAlgorithm::updateTarget(const TargetMeasurement&, std::string& error) {
    ++algorithm_calls.update_target;
    error.clear();
    return true;
}

bool MidcourseAlgorithm::update(const MidcourseVehicleState&, MidCourseOutput& output, std::string& error) {
    ++algorithm_calls.update;
    test_now_ms += algorithm_calls.update_advance_ms;
    if (algorithm_calls.fail_update) {
        error = "测试注入的算法原始错误";
        return false;
    }
    output.cmd.mode = impl_->mode;
    if (impl_->mode == MidcourseControlMode::VelocityAcceleration ||
        impl_->mode == MidcourseControlMode::Velocity) {
        VelocityAccelerationCommand command{0.009278524384440798, 0.27982782173076415,
                                            0.013101633880611299,
                                            impl_->mode == MidcourseControlMode::Velocity ? 0.0 : 0.006265106536505695,
                                            impl_->mode == MidcourseControlMode::Velocity ? 0.0 : 0.4904096053615025,
                                            impl_->mode == MidcourseControlMode::Velocity ? 0.0 : -0.0014927602889805757,
                                            std::nullopt};
        if (!algorithm_calls.omit_yaw) command.yaw_rad = 1.5376504939768798;
        output.cmd.value = command;
    } else {
        AttitudeCommand command;
        command.quat_body_to_ned = {0.70710678, -0.00001, 0.0, 0.70710678};
        command.thrust_body = {-0.0001, 0.0, 0.34567};
        output.cmd.value = command;
    }
    output.eta_seconds = 41.447048715550814;
    output.following = algorithm_calls.following;
    output.terminal_confirmed = false;
    output.handover_ready = algorithm_calls.handover_ready;
    error.clear();
    return true;
}

bool MidcourseAlgorithm::updateGimbal(const MidcourseVehicleState& vehicle, const TwoAxisGimbalState& state,
                                      TwoAxisGimbalCommand& output, std::string& error) {
    ++algorithm_calls.update_gimbal;
    algorithm_calls.last_gimbal_vehicle = vehicle;
    algorithm_calls.last_gimbal_state = state;
    if (algorithm_calls.fail_update_gimbal) {
        error = "测试注入的 updateGimbal 错误";
        return false;
    }
    output.mode = algorithm_calls.gimbal_mode;
    output.az_rad = algorithm_calls.invalid_gimbal_output ? std::numeric_limits<double>::quiet_NaN() : kTestPi / 6.0;
    output.el_rad = -kTestPi / 4.0;
    error.clear();
    return true;
}

bool MidcourseAlgorithm::getTelemetry(MidcourseTelemetry& output, std::string& error) {
    ++algorithm_calls.get_telemetry;
    if (algorithm_calls.fail_get_telemetry) {
        error = "测试注入的 getTelemetry 错误";
        return false;
    }
    output = MidcourseTelemetry{};
    output.seq = static_cast<std::uint32_t>(algorithm_calls.update);
    output.ned_origin = {39.9, 116.3, 0.0F, 50.0F};
    output.target_age_s = 0.25;
    output.phase = MidcoursePhase::TrajectoryTracking;
    output.handover_feasible = true;
    output.handover_geo = {39.905, 116.302, 80.0F, 130.0F};
    output.handover_vel_ned_m_s = {12.5, -3.5, -1.0};
    output.handover_t_h_s = 18.0;
    output.eta_s = 11.5;
    output.handover_ready = algorithm_calls.handover_ready;
    output.trajectory_kind = MidcourseTrajectoryKind::Handover;
    output.trajectory_id = 7;
    output.trajectory_t_s = 6.5;
    output.trajectory_duration_s = 18.0;
    output.trajectory_point_count = 2;
    output.trajectory_points[0] = {0.0F, {0.0F, 0.0F, -30.0F}};
    output.trajectory_points[1] = {0.5F, {10.2F, -3.4F, -25.0F}};
    output.trajectory_points[2] = {99.0F, {999.0F, 999.0F, 999.0F}};
    error.clear();
    return true;
}

}  // namespace plane::algorithm

int main() {
    try {
        auto sink = std::make_shared<CaptureSink>();
        auto logger = std::make_shared<spdlog::logger>("中制导日志测试", sink);
        logger->set_level(spdlog::level::trace);
        spdlog::set_default_logger(logger);
        plane::core::EventBus events;
        plane::core::AppConfig config;
        require(config.midcourse_handover_signal == plane::core::MidcourseHandoverSignal::HandoverReady &&
                    config.terminal_guidance_enter_on_handover,
                "AppConfig 默认值应为 handover_signal=handover_ready 且 enter_on_handover=true");
        config.terminal_guidance_enter_on_handover = false;
        config.bt_update_rate_hz = 20;
        config.pod_model = "aisheng-d75";
        config.midcourse_target_history_size = 20;
        config.midcourse_target_timeout_ms = 5000;
        config.midcourse_algorithm.update_dt_s = config.bt_tick_period_s();
        config.midcourse_algorithm.seeker_type = plane::algorithm::MidcourseSeekerType::Strapdown;
        config.midcourse_algorithm.enable_internal_terminal_confirmation = false;
        config.midcourse_algorithm.max_horizontal_speed_m_s = 30.126;
        config.midcourse_algorithm.max_climb_speed_m_s = 5.004;
        config.midcourse_algorithm.max_descent_speed_m_s = 5.006;
        config.midcourse_algorithm.cmd_accel_max_m_s2 = 5.126;
        config.midcourse_algorithm.yaw_rate_max_deg_s = 30.126;
        config.gimbal_degrees = plane::core::TwoAxisGimbalDegreesConfig{
            -0.001 * kTestRadToDeg, 1.2 * kTestRadToDeg,
            -1.1 * kTestRadToDeg, 1.1 * kTestRadToDeg,
            -1.2 * kTestRadToDeg, 0.4 * kTestRadToDeg,
            0.8 * kTestRadToDeg, 0.7 * kTestRadToDeg, 0.25};
        config.midcourse_algorithm.platform_direction_count = 12;
        config.midcourse_algorithm.handover_terminal_weight = 2.5;
        config.midcourse_algorithm.short_prediction_max_s = 18.5;
        config.midcourse_algorithm.mode_hysteresis = 1.8;
        config.midcourse_algorithm.mode_dwell_s = 4.0;
        config.midcourse_algorithm.anchor_smooth_max_m = 17.0;
        config.midcourse_algorithm.anchor_smooth_speed_k = 1.5;
        config.midcourse_algorithm.follow_gain_k = 0.25;
        config.midcourse_algorithm.follow_ref_natural_freq = 1.5;
        config.midcourse_algorithm.follow_ref_damping_ratio = 0.85;
        config.midcourse_algorithm.follow_ref_max_accel_m_s2 = 6.126;
        config.midcourse_algorithm.follow_ref_max_speed_m_s = 12.344;
        config.midcourse_algorithm.handover_ready_hold_s = 0.75;
        config.midcourse_algorithm.handover_ready_exit_scale = 1.2;
        FakeFlightControl flight;
        flight.terminal_status = plane::flight_control::TerminalGuidanceStatus{
            false, 0, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now()};
        FakeStateStore state;
        state.value.geoPos = target(0).geoPos;
        state.value.geoPos.latitude = -30.12345678;
        state.value.startPos = target(1).geoPos;
        state.value.vn_m_s = 7.124F;
        state.value.ve_m_s = -0.001F;
        state.value.vd_m_s = 9.996F;
        state.value.roll_deg = 10.0F;
        state.value.pitch_deg = -20.0F;
        state.value.yaw_deg = 42.0F;
        plane::target::TargetStore store(events, config);
        require(store.start(), "日志测试目标缓存启动失败");
        FakeCamera camera(flight.operations);
        plane::task::MidcourseController controller(events, config, flight, state, store, camera);
        controller.start();
        int next_target_index = 0;
        auto publish_session_history = [&]() {
            for (int count = 0; count < 20; ++count) {
                events.publish(plane::communication::events::kGcsTargetReceived, target(next_target_index++));
            }
        };
        publish_session_history();
        std::string error;
        auto tick = [&](std::int64_t elapsed_ms) {
            test_now_ms = 1'000'000 + elapsed_ms;
            error.clear();
            require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                    "日志测试控制 tick 失败: " + error);
        };
        require(controller.begin("log-target", store.gcs_target_revision(), error), "日志测试会话启动失败");
        publish_session_history();
        tick(0);
        require(algorithm_calls.last_init_gimbal &&
                    std::abs(algorithm_calls.last_init_gimbal->mount_yaw_rad + 0.001) < 1e-12 &&
                    std::abs(algorithm_calls.last_init_gimbal->mount_pitch_rad - 1.2) < 1e-12 &&
                    std::abs(algorithm_calls.last_init_gimbal->az_min_rad + 1.1) < 1e-12 &&
                    std::abs(algorithm_calls.last_init_gimbal->az_max_rad - 1.1) < 1e-12 &&
                    std::abs(algorithm_calls.last_init_gimbal->el_min_rad + 1.2) < 1e-12 &&
                    std::abs(algorithm_calls.last_init_gimbal->el_max_rad - 0.4) < 1e-12 &&
                    std::abs(algorithm_calls.last_init_gimbal->az_rate_max_rad_s - 0.8) < 1e-12 &&
                    std::abs(algorithm_calls.last_init_gimbal->el_rate_max_rad_s - 0.7) < 1e-12 &&
                    std::abs(algorithm_calls.last_init_gimbal->state_timeout_s - 0.25) < 1e-12,
                "云台角度配置未在算法初始化前转换为弧度");
        require_update_pairs(*sink, {1'000'000});
        for (int index = 1; index <= 9; ++index) {
            test_now_ms = 1'000'000 + index * 50;
            if (index <= 2) {
                events.publish(plane::communication::events::kGcsTargetReceived, target(next_target_index++));
            }
            tick(index * 50);
        }
        tick(499);
        require_update_pairs(*sink, {1'000'000});
        require(algorithm_calls.update == 11 && flight.velocity_calls == 11,
                "日志降频期间未逐 tick 调用算法并下发控制");
        tick(500);
        require_update_pairs(*sink, {1'000'000});
        tick(1000);
        require_update_pairs(*sink, {1'000'000, 1'001'000});
        require(algorithm_calls.update == 13 && algorithm_calls.update_gimbal == 13 &&
                    flight.velocity_calls == 13 && camera.gimbal_set_calls == 13,
                "1000 毫秒日志边界影响了逐 tick 飞行或云台算法调用");
        require(algorithm_calls.last_gimbal_state && algorithm_calls.last_gimbal_state->valid &&
                    std::abs(algorithm_calls.last_gimbal_state->az_rad - 15.0 * kTestPi / 180.0) < 1e-12 &&
                    std::abs(algorithm_calls.last_gimbal_state->el_rad + 10.0 * kTestPi / 180.0) < 1e-12 &&
                    std::abs(algorithm_calls.last_gimbal_state->az_rate_rad_s - 2.0 * kTestPi / 180.0) < 1e-12 &&
                    std::abs(algorithm_calls.last_gimbal_state->el_rate_rad_s + 4.0 * kTestPi / 180.0) < 1e-12 &&
                    algorithm_calls.last_gimbal_state->timestamp_ms == 123456,
                "吊舱反馈未按 yaw/pitch 度制直接转换为算法 az/el 弧度制");
        require(algorithm_calls.last_gimbal_vehicle && algorithm_calls.last_gimbal_vehicle->quat_body_to_ned,
                "两轴云台控制未传入 body->NED 四元数");
        double actual_quaternion_norm = 0.0;
        for (const double value : *algorithm_calls.last_gimbal_vehicle->quat_body_to_ned) {
            actual_quaternion_norm += value * value;
        }
        require(std::abs(actual_quaternion_norm - 1.0) < 1e-12, "body->NED 四元数未归一化");
        require(camera.last_angles && std::abs(camera.last_angles->yaw_deg - 30.0) < 1e-12 &&
                    std::abs(camera.last_angles->pitch_deg + 45.0) < 1e-12,
                "算法 az/el 弧度输出未直接转换为吊舱 yaw/pitch 角度");
        require(algorithm_calls.update_target == 2 && sink->matching("::updateTarget 输入:").size() == 2 &&
                    sink->matching("::updateTarget 输出:").size() == 2,
                "updateTarget 日志不应跟随 update 降频");
        const auto velocity_output = sink->matching("::update 输出:").front().text;
        require_fields(velocity_output, {"mode=Velocity", "VelocityAccelerationCommand{", "vn_m_s=0.01",
                                        "ve_m_s=0.28", "vd_m_s=0.01", "an_m_s2=0.00", "ae_m_s2=0.00", "ad_m_s2=0.00",
                                        "yaw_rad=1.54", "eta_seconds=41.45", "following=false",
                                        "terminal_confirmed=false", "handover_ready=false", "返回值=true", "error="});
        require(flight.last_velocity &&
                    std::abs(flight.last_velocity->yaw_deg - 1.5376504939768798 * 180.0 / kTestPi) < 1e-6,
                "Velocity 模式未按期望航向换算后下发纯速度");
        require(velocity_output.find("-0.00") == std::string::npos, "两位小数日志不应保留负零");
        require_fields(sink->matching("::update 输入:").front().text,
                       {"geoPos={latitude=-30.123457 longitude=120.000000 height=20.0 altitude=300.0}", "startPos={latitude=",
                        "vn_m_s=7.12", "ve_m_s=0.00", "vd_m_s=10.00", "yaw_rad=0.73",
                        "quat_body_to_ned=["});
        const auto gimbal_outputs = sink->matching("MidcourseAlgorithm::updateGimbal 输出:");
        require(gimbal_outputs.size() == 2, "updateGimbal 成功日志未按首次及 1 Hz 输出");
        require_fields(gimbal_outputs.front().text,
                       {"返回值=true", "mode=AngleTrack", "az_rad=0.52", "el_rad=-0.79",
                        "pod_angles={yaw_deg=30.00 pitch_deg=-45.00}", "error="});
        const auto init_input = sink->matching("::init 输入:").front().text;
        require_fields(init_input,
                       {"history=[", "timestamp_ms=1800000020000", "timestamp_ms=1800000039000", "ned_ref={",
                        "max_horizontal_speed_m_s=30.13", "max_climb_speed_m_s=5.00",
                        "max_descent_speed_m_s=5.01", "cmd_accel_max_m_s2=5.13", "update_dt_s=",
                        "yaw_rate_max_deg_s=30.13", "recovery_vz_deadband_m_s=0.10",
                        "recovery_altitude_tolerance_m=0.3", "confirm_hold_s=", "seeker_type=TwoAxisGimbal",
                        "gimbal.mount_yaw_rad=0.00", "gimbal.mount_pitch_rad=1.20", "gimbal.az_min_rad=-1.10",
                        "gimbal.az_max_rad=1.10", "gimbal.el_min_rad=-1.20", "gimbal.el_max_rad=0.40",
                        "gimbal.az_rate_max_rad_s=0.80", "gimbal.el_rate_max_rad_s=0.70",
                        "gimbal.state_timeout_s=0.25", "platform_direction_count=12",
                        "handover_terminal_weight=2.5", "short_prediction_max_s=18.5",
                        "mode_hysteresis=1.8", "mode_dwell_s=4",
                        "anchor_smooth_max_m=17", "anchor_smooth_speed_k=1.5",
                        "follow_gain_k=0.25", "follow_ref_natural_freq=1.5",
                        "follow_ref_damping_ratio=0.85", "follow_ref_max_accel_m_s2=6.13",
                        "follow_ref_max_speed_m_s=12.34",
                        "handover_ready_hold_s=0.75", "handover_ready_exit_scale=1.2"});
        require(init_input.find("v_cruise_m_s=") == std::string::npos &&
                    init_input.find("approach_brake_k=") == std::string::npos &&
                    init_input.find("tau_ff_s=") == std::string::npos &&
                    init_input.find("r_min_m=") == std::string::npos &&
                    init_input.find("follow_filter_a=") == std::string::npos &&
                    init_input.find("follow_vel_tau_s=") == std::string::npos,
                "初始化日志仍包含已移除的中制导配置字段");

        // 新会话不继承上一会话的日志时间，两个输出模式都保留完整字段。
        controller.stop();
        config.midcourse_algorithm.control_output_mode = plane::algorithm::MidcourseControlMode::Attitude;
        test_now_ms = 1'001'001;
        require(controller.begin("log-target", store.gcs_target_revision(), error), "姿态日志会话启动失败");
        publish_session_history();
        tick(1001);
        require_update_pairs(*sink, {1'000'000, 1'001'000, 1'001'001});
        require(algorithm_calls.init == 2 && sink->matching("::init 输入:").size() == 2 &&
                    sink->matching("::init 输出:").size() == 2,
                "每次 init 调用都应记录完整输入输出");
        require_fields(sink->matching("::update 输出:").back().text,
                       {"mode=Attitude", "AttitudeCommand{",
                        "quat_body_to_ned=[0.7071, 0.0000, 0.0000, 0.7071]",
                        "thrust_body=[0.000, 0.000, 0.346]", "返回值=true"});

        // 上次记录后仅经过 1 毫秒，update 失败仍须立即成对记录原始错误。
        algorithm_calls.fail_update = true;
        test_now_ms = 1'001'002;
        const int auto_lock_before_failed_update = camera.enable_calls;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Failure,
                "注入的 update 失败未终止当前 tick");
        require_update_pairs(*sink, {1'000'000, 1'001'000, 1'001'001, 1'001'002});
        require_fields(sink->matching("::update 输出:").back().text,
                       {"返回值=false", "output=<无有效输出>", "error=测试注入的算法原始错误"});
        require(error == "中制导 update 失败: 测试注入的算法原始错误", "update 失败未保留原始错误");
        require(algorithm_calls.update == 15 && flight.velocity_calls == 13 && flight.attitude_calls == 1,
                "失败的 update 仍下发了控制指令");
        require(camera.enable_calls == auto_lock_before_failed_update,
                "失败的 update 不得触发导引头自动锁定");

        controller.stop();
        algorithm_calls.fail_update = false;
        algorithm_calls.omit_yaw = true;
        config.midcourse_algorithm.control_output_mode = plane::algorithm::MidcourseControlMode::VelocityAcceleration;
        test_now_ms = 1'001'003;
        require(controller.begin("log-target", store.gcs_target_revision(), error), "缺省航向日志会话启动失败");
        publish_session_history();
        tick(1003);
        require_fields(sink->matching("::update 输出:").back().text,
                       {"mode=VelocityAcceleration", "an_m_s2=0.01", "ae_m_s2=0.49", "yaw_rad=nullopt", "返回值=true"});
        require(flight.last_velocity && std::abs(flight.last_velocity->yaw_deg - 42.0) < 1e-6,
                "VelocityAcceleration 模式缺省航向未回退本机当前航向并下发纯速度");
        require_update_pairs(*sink, {1'000'000, 1'001'000, 1'001'001, 1'001'002, 1'001'003});
        controller.stop();

        // init 自身耗时跨过超时阈值时，不应再调用 update 或下发控制。
        config.midcourse_target_timeout_ms = 10;
        test_now_ms = 1'002'000;
        algorithm_calls.init_advance_ms = 11;
        const int init_before_slow_init = algorithm_calls.init;
        const int update_before_slow_init = algorithm_calls.update;
        const int controls_before_slow_init = flight.velocity_calls + flight.attitude_calls;
        require(controller.begin("log-target", store.gcs_target_revision(), error), "初始化耗时超时场景启动失败");
        publish_session_history();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Failure &&
                    error.find("中制导目标雷达信息超时:") == 0 &&
                    error.find("未更新时长=11毫秒 target_timeout_ms=10") != std::string::npos,
                "init 耗时跨过阈值后应返回目标超时: " + error);
        require(algorithm_calls.init == init_before_slow_init + 1 &&
                    algorithm_calls.update == update_before_slow_init &&
                    flight.velocity_calls + flight.attitude_calls == controls_before_slow_init,
                "init 耗时跨过阈值后仍调用了 update 或下发控制");
        require_update_pairs(*sink, {1'000'000, 1'001'000, 1'001'001, 1'001'002, 1'001'003});
        controller.stop();

        // update 返回成功但计算期间跨过超时阈值时，仍须拦截本次控制下发（默认 handover_ready 模式）。
        algorithm_calls.init_advance_ms = 0;
        algorithm_calls.update_advance_ms = 11;
        algorithm_calls.following = false;
        algorithm_calls.handover_ready = true;
        test_now_ms = 1'003'000;
        const int update_before_slow_update = algorithm_calls.update;
        const int controls_before_slow_update = flight.velocity_calls + flight.attitude_calls;
        const int auto_lock_before_slow_update = camera.enable_calls;
        require(controller.begin("log-target", store.gcs_target_revision(), error), "算法计算耗时超时场景启动失败");
        publish_session_history();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Failure &&
                    error.find("中制导目标雷达信息超时:") == 0 &&
                    error.find("未更新时长=11毫秒 target_timeout_ms=10") != std::string::npos,
                "update 耗时跨过阈值后应返回目标超时: " + error);
        require(algorithm_calls.update == update_before_slow_update + 1 &&
                    flight.velocity_calls + flight.attitude_calls == controls_before_slow_update,
                "update 耗时跨过阈值后仍下发控制");
        require(camera.enable_calls == auto_lock_before_slow_update + 1,
                "有效 handover_ready 输出后应先触发自动锁定，再处理后续目标超时");
        require_update_pairs(*sink,
                             {1'000'000, 1'001'000, 1'001'001, 1'001'002, 1'001'003, 1'003'011});
        controller.stop();

        // 默认 handover_ready 模式下：handover_ready 只表示中制导侧允许交班；飞控状态必须有效、ready 且为 NotStarted。
        algorithm_calls.update_advance_ms = 0;
        algorithm_calls.omit_yaw = false;
        algorithm_calls.following = true;
        algorithm_calls.handover_ready = false;
        config.midcourse_target_timeout_ms = 5000;
        config.midcourse_algorithm.control_output_mode = plane::algorithm::MidcourseControlMode::VelocityAcceleration;
        test_now_ms = 1'004'000;
        flight.terminal_status = plane::flight_control::TerminalGuidanceStatus{
            false, 0, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now()};
        const int auto_lock_before_handover_session = camera.enable_calls;
        require(controller.begin("log-target", store.gcs_target_revision(), error), "交班条件测试会话启动失败");
        publish_session_history();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "交班条件测试初始化失败: " + error);
        const auto snapshot = controller.latest_state();
        require(snapshot.has_value(), "有效 update 后应生成 MidcourseState 快照");
        require(snapshot->seq == static_cast<std::uint32_t>(algorithm_calls.update) &&
                    snapshot->phase == "TrajectoryTracking" && snapshot->handover_feasible &&
                    snapshot->trajectory_kind == "Handover" && snapshot->trajectory_id == 7 &&
                    snapshot->trajectory_point_count == 2 && snapshot->trajectory_points.size() == 2 &&
                    snapshot->trajectory_points[1].pos_ned_m[0] == 10.2F,
                "MidcourseState 快照字段或有效轨迹点数映射错误");

        // getTelemetry 失败不应中断中制导，且告警按 1 Hz 限频。
        algorithm_calls.fail_get_telemetry = true;
        const auto warn_before = sink->matching("MidcourseAlgorithm::getTelemetry 失败").size();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "getTelemetry 失败不应终止中制导: " + error);
        test_now_ms += 500;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "getTelemetry 连续失败不应终止中制导: " + error);
        require(sink->matching("MidcourseAlgorithm::getTelemetry 失败").size() == warn_before + 1,
                "getTelemetry 失败告警应按 1 Hz 限频");
        test_now_ms += 500;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "getTelemetry 跨秒失败不应终止中制导: " + error);
        require(sink->matching("MidcourseAlgorithm::getTelemetry 失败").size() == warn_before + 2,
                "getTelemetry 跨 1 秒后应再次记录失败告警");
        algorithm_calls.fail_get_telemetry = false;

        // Hold 只清理待发任务角度，updateGimbal 失败只告警且不影响飞行控制。
        algorithm_calls.gimbal_mode = plane::algorithm::TwoAxisGimbalControlMode::Hold;
        const int gimbal_before_hold = algorithm_calls.update_gimbal;
        const int flight_before_hold = flight.velocity_calls + flight.attitude_calls;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    algorithm_calls.update_gimbal == gimbal_before_hold + 1 && !camera.last_angles &&
                    flight.velocity_calls + flight.attitude_calls == flight_before_hold + 1,
                "Hold 未清除任务角度或影响了飞行中制导");

        algorithm_calls.gimbal_mode = plane::algorithm::TwoAxisGimbalControlMode::AngleTrack;
        algorithm_calls.fail_update_gimbal = true;
        const auto gimbal_warn_before = sink->matching("MidcourseAlgorithm::updateGimbal 输出:").size();
        const int flight_before_gimbal_failure = flight.velocity_calls + flight.attitude_calls;
        test_now_ms += 1;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    flight.velocity_calls + flight.attitude_calls == flight_before_gimbal_failure + 1,
                "updateGimbal 失败不应终止飞行中制导");
        auto gimbal_warnings = sink->matching("MidcourseAlgorithm::updateGimbal 输出:");
        require(gimbal_warnings.size() == gimbal_warn_before + 1 &&
                    gimbal_warnings.back().level == spdlog::level::warn &&
                    gimbal_warnings.back().text.find("返回值=false") != std::string::npos &&
                    gimbal_warnings.back().text.find("output=<无有效输出>") != std::string::npos &&
                    gimbal_warnings.back().text.find("测试注入的 updateGimbal 错误") != std::string::npos,
                "updateGimbal 失败未输出预期 warn 日志");
        test_now_ms += 500;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "连续 updateGimbal 失败不应终止飞行中制导");
        require(sink->matching("MidcourseAlgorithm::updateGimbal 输出:").size() == gimbal_warn_before + 1,
                "updateGimbal 连续失败告警未按 1 Hz 限频");
        test_now_ms += 500;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "跨秒 updateGimbal 失败不应终止飞行中制导");
        require(sink->matching("MidcourseAlgorithm::updateGimbal 输出:").size() == gimbal_warn_before + 2,
                "updateGimbal 跨 1 秒后未再次记录失败告警");
        algorithm_calls.fail_update_gimbal = false;
        algorithm_calls.invalid_gimbal_output = true;
        test_now_ms += 1000;
        const auto invalid_output_warn_before = sink->matching("AngleTrack 角度必须为有限数").size();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    !camera.last_angles,
                "非法云台角度输出不应终止飞行或继续下发角度");
        require(sink->matching("AngleTrack 角度必须为有限数").size() == invalid_output_warn_before + 1,
                "非法云台角度输出未记录告警");
        algorithm_calls.invalid_gimbal_output = false;

        // 人工机械接管后，本次会话停止后续 updateGimbal；交班自动锁定仍可接管。
        camera.allow_task_gimbal = false;
        const int gimbal_before_manual_takeover = algorithm_calls.update_gimbal;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    algorithm_calls.update_gimbal == gimbal_before_manual_takeover + 1 &&
                    !camera.task_gimbal_active,
                "人工接管未停止任务云台控制");
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    algorithm_calls.update_gimbal == gimbal_before_manual_takeover + 1,
                "人工接管后仍调用 updateGimbal");
        require(!sink->matching("人工吊舱机械指令已接管").empty(), "人工接管未记录中文提示");

        require(camera.enable_calls == auto_lock_before_handover_session,
                "handover_ready 模式下 following=true 但 handover_ready=false 时不得请求自动锁定");
        config.terminal_guidance_enter_on_handover = true;
        flight.terminal_status = plane::flight_control::TerminalGuidanceStatus{
            true, 0x0F, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now()};
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    camera.enable_calls == auto_lock_before_handover_session &&
                    flight.release_calls == 0 && flight.start_terminal_calls == 0,
                "handover_ready 模式下 following=true 但 handover_ready=false 时即使飞控就绪也不得交班或请求自动锁定");
        config.terminal_guidance_enter_on_handover = false;

        test_now_ms = 1'006'000;
        algorithm_calls.following = false;
        algorithm_calls.handover_ready = true;
        const auto handover_ready_logs_before =
            sink->matching("中制导已具备交接: handover_signal=handover_ready").size();
        const auto operations_before_auto_lock = flight.operations.size();
        const int auto_lock_before_handover_ready = camera.enable_calls;
        flight.terminal_status.reset();
        flight.record_terminal_status = true;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "没有飞控末制导状态时不得交班");
        flight.record_terminal_status = false;
        require(sink->matching("中制导已具备交接: handover_signal=handover_ready").size() ==
                    handover_ready_logs_before + 1,
                "handover_ready=true 的 update 输出后未单独记录带判断条件的交接提示");
        require(camera.enable_calls == auto_lock_before_handover_ready + 1 &&
                    flight.operations.size() == operations_before_auto_lock + 3 &&
                    flight.operations[operations_before_auto_lock] == "auto_lock_on" &&
                    flight.operations[operations_before_auto_lock + 1] == "setpoint" &&
                    flight.operations[operations_before_auto_lock + 2] == "terminal_status",
                "首次 handover_ready=true 的顺序必须为自动锁定请求、中制导设定值、PX4 状态检查");

        flight.terminal_status = plane::flight_control::TerminalGuidanceStatus{
            true, 0x0F, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now() -
                std::chrono::milliseconds(config.terminal_guidance_status_validity_ms + 1)};
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "超过有效期的飞控末制导状态不得交班");

        flight.terminal_status = plane::flight_control::TerminalGuidanceStatus{
            false, 0, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now()};
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "ready=false 时不得交班");

        flight.terminal_status = plane::flight_control::TerminalGuidanceStatus{
            true, 0x0F, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now()};
        test_now_ms += 1000;
        const auto operations_before_disabled_handover = flight.operations.size();
        const auto disabled_logs_before = sink->matching("terminal_guidance.enter_on_handover=false").size();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "enter_on_handover=false 时交班条件满足后应持续运行中制导: " + error);
        require(flight.release_calls == 0 && flight.start_terminal_calls == 0,
                "enter_on_handover=false 时不得释放中制导设定值发布权或下发 Start");
        require(flight.operations.size() == operations_before_disabled_handover + 2 &&
                    flight.operations[operations_before_disabled_handover] == "setpoint" &&
                    flight.operations[operations_before_disabled_handover + 1] == "setpoint",
                "enter_on_handover=false 时应持续下发中制导设定值");
        require(sink->matching("terminal_guidance.enter_on_handover=false").size() == disabled_logs_before + 1,
                "持续满足交班条件时禁止交班提示应只记录一次");

        flight.terminal_status = plane::flight_control::TerminalGuidanceStatus{
            false, 0, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now()};
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "交班条件退出时中制导应持续运行");
        flight.terminal_status = plane::flight_control::TerminalGuidanceStatus{
            true, 0x0F, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now()};
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "交班条件再次满足时中制导应持续运行");
        require(sink->matching("terminal_guidance.enter_on_handover=false").size() == disabled_logs_before + 2,
                "交班条件退出后再次满足时应重新记录禁止交班提示");
        require(camera.enable_calls == auto_lock_before_handover_ready + 1,
                "同一中制导会话持续或重新进入 handover_ready 不得重复创建自动锁定请求");
        require(sink->matching("中制导已具备交接: handover_signal=handover_ready").size() ==
                    handover_ready_logs_before + 2,
                "handover_ready 持续为 true 时应随下一次 update 输出再次记录交接提示");

        algorithm_calls.handover_ready = false;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "handover_ready 退出时中制导应持续运行");
        algorithm_calls.handover_ready = true;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running,
                "handover_ready 再次进入时中制导应持续运行");
        require(camera.enable_calls == auto_lock_before_handover_ready + 1,
                "同一中制导会话 handover_ready=true→false→true 不得重复创建自动锁定请求");

        config.terminal_guidance_enter_on_handover = true;
        const auto operations_before_handover = flight.operations.size();
        const auto handover_complete_logs_before =
            sink->matching("中末制导交班条件满足: handover_ready=true ready=true state=NotStarted").size();
        flight.record_terminal_status = true;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Handover,
                "有效 ready+NotStarted 状态未触发交班: " + error);
        flight.record_terminal_status = false;
        require(sink->matching("中末制导交班条件满足: handover_ready=true ready=true state=NotStarted").size() ==
                    handover_complete_logs_before + 1,
                "handover_ready 模式交班时未输出包含 handover_ready=true 的交班满足日志");
        require(!controller.latest_state().has_value(), "交班后应立即清空 MidcourseState 快照");
        require(flight.release_calls == 1 && flight.start_terminal_calls == 1 &&
                    flight.last_start_link_generation == 1,
                "交班未释放中制导设定值发布权或未下发 Start");
        require(flight.operations.size() == operations_before_handover + 4 &&
                    flight.operations[operations_before_handover] == "setpoint" &&
                    flight.operations[operations_before_handover + 1] == "terminal_status" &&
                    flight.operations[operations_before_handover + 2] == "release" &&
                    flight.operations[operations_before_handover + 3] == "start",
                "交班顺序必须为最后设定值、PX4 状态检查、release、Start");
        controller.stop();

        // following 配置模式：handover_ready=true 且 following=false 不触发，following=true 且 handover_ready=false 触发并交班。
        config.midcourse_handover_signal = plane::core::MidcourseHandoverSignal::Following;
        config.terminal_guidance_enter_on_handover = true;
        algorithm_calls.handover_ready = true;
        algorithm_calls.following = false;
        flight.terminal_status = plane::flight_control::TerminalGuidanceStatus{
            true, 0x0F, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now()};
        test_now_ms = 1'008'000;
        const int auto_lock_before_following_mode = camera.enable_calls;
        const int release_before_following_mode = flight.release_calls;
        const int start_before_following_mode = flight.start_terminal_calls;
        const auto following_prompts_before = sink->matching("中制导已具备交接: handover_signal=following").size();
        const auto following_complete_before =
            sink->matching("中末制导交班条件满足: following=true ready=true state=NotStarted").size();
        require(controller.begin("log-target", store.gcs_target_revision(), error), "following 模式会话启动失败");
        publish_session_history();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    camera.enable_calls == auto_lock_before_following_mode &&
                    flight.release_calls == release_before_following_mode &&
                    flight.start_terminal_calls == start_before_following_mode &&
                    sink->matching("中制导已具备交接: handover_signal=following").size() == following_prompts_before,
                "following 模式下 handover_ready=true 但 following=false 时不得触发自动锁定、交接提示或交班");
        algorithm_calls.handover_ready = false;
        algorithm_calls.following = true;
        test_now_ms += 50;
        const auto ops_before_following_handover = flight.operations.size();
        flight.record_terminal_status = true;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Handover,
                "following 模式下 following=true 且飞控就绪时未触发交班: " + error);
        flight.record_terminal_status = false;
        require(camera.enable_calls == auto_lock_before_following_mode + 1 &&
                    flight.release_calls == release_before_following_mode + 1 &&
                    flight.start_terminal_calls == start_before_following_mode + 1 &&
                    sink->matching("中制导已具备交接: handover_signal=following").size() ==
                        following_prompts_before + 1 &&
                    sink->matching("中末制导交班条件满足: following=true ready=true state=NotStarted").size() ==
                        following_complete_before + 1 &&
                    flight.operations.size() == ops_before_following_handover + 5 &&
                    flight.operations[ops_before_following_handover] == "auto_lock_on" &&
                    flight.operations[ops_before_following_handover + 1] == "setpoint" &&
                    flight.operations[ops_before_following_handover + 2] == "terminal_status" &&
                    flight.operations[ops_before_following_handover + 3] == "release" &&
                    flight.operations[ops_before_following_handover + 4] == "start",
                "following 模式交班顺序、交接提示或交班日志不符合预期");
        controller.stop();
        config.midcourse_handover_signal = plane::core::MidcourseHandoverSignal::HandoverReady;

        // 中制导启动不以前置末制导状态为门槛；状态缺失或未复位时各告警一次并继续下发控制。
        algorithm_calls.following = false;
        algorithm_calls.handover_ready = false;
        flight.terminal_status.reset();
        const auto startup_warn_before = sink->matching("中制导启动时飞控末制导状态异常").size();
        require(controller.begin("log-target", store.gcs_target_revision(), error), "末制导状态缺失场景会话启动失败");
        publish_session_history();
        const int setpoint_calls_before_missing = flight.velocity_calls + flight.attitude_calls;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    flight.velocity_calls + flight.attitude_calls == setpoint_calls_before_missing + 1,
                "末制导状态缺失时应告警并继续启动中制导: " + error);
        auto startup_warnings = sink->matching("中制导启动时飞控末制导状态异常");
        require(startup_warnings.size() == startup_warn_before + 1 &&
                    startup_warnings.back().level == spdlog::level::warn &&
                    startup_warnings.back().text.find("状态在有效期内=false") != std::string::npos &&
                    startup_warnings.back().text.find("state=<无>") != std::string::npos,
                "末制导状态缺失时未输出预期 warn 日志");
        controller.stop();

        flight.terminal_status = plane::flight_control::TerminalGuidanceStatus{
            false, 0, plane::flight_control::TerminalGuidanceState::Striking, 1,
            std::chrono::steady_clock::now()};
        require(controller.begin("log-target", store.gcs_target_revision(), error), "末制导未复位场景会话启动失败");
        publish_session_history();
        const int setpoint_calls_before_unreset = flight.velocity_calls + flight.attitude_calls;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    flight.velocity_calls + flight.attitude_calls == setpoint_calls_before_unreset + 1,
                "末制导未复位时应告警并继续启动中制导: " + error);
        startup_warnings = sink->matching("中制导启动时飞控末制导状态异常");
        require(startup_warnings.size() == startup_warn_before + 2 &&
                    startup_warnings.back().level == spdlog::level::warn &&
                    startup_warnings.back().text.find("状态在有效期内=true") != std::string::npos &&
                    startup_warnings.back().text.find("state=Striking") != std::string::npos,
                "末制导未复位时未输出预期 warn 日志");
        controller.stop();

        // 自动锁定请求先于本拍设定值；即使设定值发送失败，也由任务失败清理路径关闭自动锁定。
        algorithm_calls.following = false;
        algorithm_calls.handover_ready = true;
        flight.fail_setpoint = true;
        test_now_ms = 1'010'000;
        require(controller.begin("log-target", store.gcs_target_revision(), error), "设定值失败场景会话启动失败");
        publish_session_history();
        const auto operations_before_failed_setpoint = flight.operations.size();
        const int auto_lock_before_failed_setpoint = camera.enable_calls;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Failure &&
                    error == "中制导飞控指令执行失败: 测试注入的设定值错误",
                "设定值失败场景未返回预期错误: " + error);
        require(camera.enable_calls == auto_lock_before_failed_setpoint + 1 &&
                    flight.operations.size() == operations_before_failed_setpoint + 2 &&
                    flight.operations[operations_before_failed_setpoint] == "auto_lock_on" &&
                    flight.operations[operations_before_failed_setpoint + 1] == "setpoint",
                "设定值失败场景应先请求自动锁定，再尝试本拍中制导设定值");
        flight.fail_setpoint = false;
        controller.stop();

        // 中制导全程（含满足交班信号但尚未进入末制导）按导引头有效跟踪状态暂停/恢复云台控制；
        // 丢目标后立即恢复指向，正式交班进入末制导时才结束任务云台控制。
        config.pod_model = "aisheng-d75";
        config.terminal_guidance_enter_on_handover = false;
        algorithm_calls.following = false;
        algorithm_calls.handover_ready = false;
        flight.terminal_status = plane::flight_control::TerminalGuidanceStatus{
            false, 0, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now()};
        camera.tracking = false;
        test_now_ms = 1'012'000;
        require(controller.begin("log-target", store.gcs_target_revision(), error), "云台重捕闭环会话启动失败");
        publish_session_history();
        const int gimbal_before_loop = algorithm_calls.update_gimbal;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    algorithm_calls.update_gimbal == gimbal_before_loop + 1 && camera.task_gimbal_active &&
                    camera.last_angles.has_value(),
                "未满足交班信号且未跟踪时应调用 updateGimbal 并下发角度");

        // 未满足交班信号期间若导引头已处于有效跟踪状态，暂停算法云台控制；丢目标立即恢复。
        camera.tracking = true;
        test_now_ms += 50;
        const auto pause_logs_before = sink->matching("导引头已处于有效跟踪状态，暂停中制导云台角度控制").size();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    algorithm_calls.update_gimbal == gimbal_before_loop + 1 && camera.task_gimbal_active &&
                    !camera.last_angles.has_value(),
                "有效跟踪状态未暂停 updateGimbal 或未清除待发角度");
        require(sink->matching("导引头已处于有效跟踪状态，暂停中制导云台角度控制").size() == pause_logs_before + 1,
                "首次暂停云台控制未记录中文日志");
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    sink->matching("导引头已处于有效跟踪状态，暂停中制导云台角度控制").size() ==
                        pause_logs_before + 1,
                "持续有效跟踪期间不得重复刷暂停日志");

        camera.tracking = false;
        test_now_ms += 50;
        const auto resume_logs_before = sink->matching("导引头未处于有效跟踪状态，恢复中制导云台角度控制").size();
        const auto gimbal_logs_before_resume = sink->matching("MidcourseAlgorithm::updateGimbal 输出:").size();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    algorithm_calls.update_gimbal == gimbal_before_loop + 2 && camera.last_angles.has_value(),
                "丢目标后未立即恢复 updateGimbal 控制");
        require(sink->matching("导引头未处于有效跟踪状态，恢复中制导云台角度控制").size() == resume_logs_before + 1 &&
                    sink->matching("MidcourseAlgorithm::updateGimbal 输出:").size() == gimbal_logs_before_resume + 1,
                "恢复云台控制首拍未立即输出恢复提示与 updateGimbal 日志");

        // 首次 handover_ready=true 且尚未进入末制导，导引头未跟踪时：请求自动锁定并持续控制云台。
        algorithm_calls.handover_ready = true;
        test_now_ms += 50;
        const int auto_lock_before_reacquire = camera.enable_calls;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    camera.enable_calls == auto_lock_before_reacquire + 1 && camera.task_gimbal_active &&
                    algorithm_calls.update_gimbal == gimbal_before_loop + 3 && camera.last_angles.has_value(),
                "首次满足交班信号但未进入末制导且未跟踪时，必须请求自动锁定并继续控制云台");

        // 后续 handover_ready=true、enter_on_handover=false 且飞控 ready=true 但仍未跟踪：继续指向目标。
        flight.terminal_status = plane::flight_control::TerminalGuidanceStatus{
            true, 0x0F, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now()};
        test_now_ms += 50;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    algorithm_calls.update_gimbal == gimbal_before_loop + 4 && camera.last_angles.has_value(),
                "enter_on_handover=false 且未跟踪时应持续控制云台");

        // 导引头捕获目标（tracking=true）：暂停云台控制；随后丢目标（tracking=false）：立即恢复指向。
        camera.tracking = true;
        test_now_ms += 50;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    algorithm_calls.update_gimbal == gimbal_before_loop + 4 && !camera.last_angles.has_value() &&
                    camera.task_gimbal_active,
                "满足交班信号后导引头进入有效跟踪时应暂停 updateGimbal");
        camera.tracking = false;
        test_now_ms += 50;
        const auto gimbal_logs_before_handover_resume =
            sink->matching("MidcourseAlgorithm::updateGimbal 输出:").size();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    algorithm_calls.update_gimbal == gimbal_before_loop + 5 && camera.last_angles.has_value(),
                "满足交班信号后导引头丢目标必须立即恢复 updateGimbal 重新指向目标");
        require(sink->matching("MidcourseAlgorithm::updateGimbal 输出:").size() ==
                    gimbal_logs_before_handover_resume + 1,
                "满足交班信号后丢目标恢复首拍未立即输出 updateGimbal 日志");

        // 开启 enter_on_handover 并满足交班条件：即使当拍未跟踪，交班拍也不再调用 updateGimbal 并结束任务云台控制。
        config.terminal_guidance_enter_on_handover = true;
        test_now_ms += 50;
        const int release_before_reacquire_handover = flight.release_calls;
        const int start_before_reacquire_handover = flight.start_terminal_calls;
        const auto ops_before_reacquire_handover = flight.operations.size();
        flight.record_terminal_status = true;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Handover,
                "重捕会话交班失败: " + error);
        flight.record_terminal_status = false;
        require(algorithm_calls.update_gimbal == gimbal_before_loop + 5 && !camera.task_gimbal_active &&
                    flight.release_calls == release_before_reacquire_handover + 1 &&
                    flight.start_terminal_calls == start_before_reacquire_handover + 1 &&
                    flight.operations.size() == ops_before_reacquire_handover + 4 &&
                    flight.operations[ops_before_reacquire_handover] == "setpoint" &&
                    flight.operations[ops_before_reacquire_handover + 1] == "terminal_status" &&
                    flight.operations[ops_before_reacquire_handover + 2] == "release" &&
                    flight.operations[ops_before_reacquire_handover + 3] == "start",
                "正式交班拍不得再调用 updateGimbal，且必须结束任务云台控制并按顺序交班");
        controller.stop();

        // 导引头有效跟踪暂停期间若发生人工机械接管，应立刻锁存接管；后续丢目标也不得恢复算法云台控制。
        config.terminal_guidance_enter_on_handover = false;
        algorithm_calls.following = false;
        algorithm_calls.handover_ready = false;
        camera.tracking = true;
        test_now_ms = 1'015'000;
        require(controller.begin("log-target", store.gcs_target_revision(), error), "暂停期人工接管会话启动失败");
        publish_session_history();
        const int gimbal_before_paused_override = algorithm_calls.update_gimbal;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    camera.task_gimbal_active && algorithm_calls.update_gimbal == gimbal_before_paused_override,
                "暂停期人工接管会话首拍初始化进入暂停失败");
        camera.allow_task_gimbal = false;
        test_now_ms += 50;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    !camera.task_gimbal_active && algorithm_calls.update_gimbal == gimbal_before_paused_override,
                "暂停期间人工机械接管未结束任务云台控制");
        camera.tracking = false;
        test_now_ms += 50;
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    algorithm_calls.update_gimbal == gimbal_before_paused_override,
                "暂停期间人工机械接管后，丢目标不得恢复算法云台控制");
        controller.stop();

        // 捷联式只执行飞行中制导，不进入两轴云台接口。
        config.pod_model = "jielian_a2416a";
        algorithm_calls.following = false;
        algorithm_calls.handover_ready = false;
        test_now_ms = 1'011'000;
        const int gimbal_before_strapdown = algorithm_calls.update_gimbal;
        const int gimbal_begin_before_strapdown = camera.begin_calls;
        require(controller.begin("log-target", store.gcs_target_revision(), error), "捷联式会话启动失败");
        publish_session_history();
        require(controller.tick(error) == plane::task::MidcourseController::TickResult::Running &&
                    algorithm_calls.update_gimbal == gimbal_before_strapdown &&
                    camera.begin_calls == gimbal_begin_before_strapdown,
                "Strapdown 会话不得调用 updateGimbal 或启动任务云台控制");
        controller.stop();
        require_handover_prompts(*sink);
    } catch (const std::exception& exception) {
        spdlog::set_default_logger(spdlog::stderr_color_mt("中制导日志测试错误"));
        SPDLOG_ERROR("中制导日志测试失败: {}", exception.what());
        return 1;
    }
    return 0;
}

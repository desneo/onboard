#include <spdlog/sinks/base_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "camera/camera_control_api.h"
#include "communication/communication_events.h"
#include "core/system_param_api.h"
#include "state/state_store_api.h"
#include "target/target_store.h"
#include "task/task_events.h"
#include "task/task_execution_engine.h"

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

void require(bool condition, const std::string& detail) {
    if (!condition) throw std::runtime_error(detail);
}

class CapturedLogs final : public spdlog::sinks::base_sink<std::mutex> {
   public:
    struct Entry {
        std::string text;
        Clock::time_point time;
    };

    std::vector<Entry> prompts(const std::string& track_id) {
        std::lock_guard<std::mutex> lock(mutex_);
        return prompts_locked(track_id);
    }

    bool wait_for_prompts(const std::string& track_id, std::size_t count,
                          Clock::duration timeout = 6500ms) {
        std::unique_lock<std::mutex> lock(mutex_);
        return changed_.wait_for(lock, timeout, [&] { return prompts_locked(track_id).size() >= count; });
    }

    std::size_t total_prompts() {
        std::lock_guard<std::mutex> lock(mutex_);
        return total_prompts_locked();
    }

    bool wait_for_total_prompts(std::size_t count, Clock::duration timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return changed_.wait_for(lock, timeout, [&] { return total_prompts_locked() >= count; });
    }

    bool contains(const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& entry : entries_) {
            if (entry.text.find(text) != std::string::npos) return true;
        }
        return false;
    }

    std::size_t count_containing(const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        return count_containing_locked(text);
    }

    bool wait_for_count(const std::string& text, std::size_t count, Clock::duration timeout = 2s) {
        std::unique_lock<std::mutex> lock(mutex_);
        return changed_.wait_for(lock, timeout, [&] { return count_containing_locked(text) >= count; });
    }

   protected:
    void sink_it_(const spdlog::details::log_msg& message) override {
        entries_.push_back({std::string(message.payload.data(), message.payload.size()), Clock::now()});
        changed_.notify_all();
    }

    void flush_() override {}

   private:
    std::size_t total_prompts_locked() const {
        std::size_t count = 0;
        for (const auto& entry : entries_) {
            if (entry.text.find("等待所需目标更新:") != std::string::npos) ++count;
        }
        return count;
    }

    std::size_t count_containing_locked(const std::string& text) const {
        std::size_t count = 0;
        for (const auto& entry : entries_) {
            if (entry.text.find(text) != std::string::npos) ++count;
        }
        return count;
    }

    std::vector<Entry> prompts_locked(const std::string& track_id) const {
        std::vector<Entry> result;
        const std::string field = "trackId=" + track_id + " ";
        for (const auto& entry : entries_) {
            if (entry.text.find("等待所需目标更新:") != std::string::npos &&
                entry.text.find(field) != std::string::npos) {
                result.push_back(entry);
            }
        }
        return result;
    }

    std::condition_variable changed_;
    std::vector<Entry> entries_;
};

class BlockedFlightControl final : public plane::flight_control::FlightControlApi {
   public:
    explicit BlockedFlightControl(bool armed, bool in_air = false) {
        status_.armed = armed;
        status_.connected = true;
        status_.in_air = in_air;
        status_.on_ground = !in_air;
    }

    void prepare() {
        std::lock_guard<std::mutex> lock(mutex_);
        entered_ = false;
        released_ = false;
        action_succeeds_ = false;
        takeoff_observed_ = false;
    }

    bool wait_until_entered() {
        std::unique_lock<std::mutex> lock(mutex_);
        return changed_.wait_for(lock, 2s, [&] { return entered_; });
    }

    void release() {
        std::lock_guard<std::mutex> lock(mutex_);
        released_ = true;
        changed_.notify_all();
    }

    void release_takeoff_successfully() {
        std::lock_guard<std::mutex> lock(mutex_);
        action_succeeds_ = true;
        status_.flight_mode = "Takeoff";
        status_.in_air = true;
        status_.on_ground = false;
        status_.landed_in_air = true;
        released_ = true;
        changed_.notify_all();
    }

    bool wait_until_takeoff_observed() {
        std::unique_lock<std::mutex> lock(mutex_);
        return changed_.wait_for(lock, 2s, [&] { return takeoff_observed_; });
    }

    void finish_takeoff() {
        std::lock_guard<std::mutex> lock(mutex_);
        status_.flight_mode = "Hold";
    }

    bool arm(std::string& error) override { return wait_for_release(error); }
    bool takeoff(float, std::string& error) override { return wait_for_release(error); }
    bool disarm(std::string&) override { return true; }
    bool land(std::string&) override { return true; }
    bool return_to_launch(std::string&) override { return true; }
    bool hold(std::string&) override { return true; }
    bool stop_motor(std::string&) override { return true; }
    bool goto_waypoint(const plane::common::GeoPoint&, std::string&) override { return true; }
    bool execute_route(const std::vector<plane::common::GeoPoint>&, std::string&) override { return true; }
    bool set_ned_velocity(const plane::common::NedVelocity&, std::string&) override {
        ++setpoint_calls;
        return true;
    }
    bool set_ned_velocity_acceleration(const plane::common::VelocityCommand&, double,
                                       std::string&) override {
        ++setpoint_calls;
        return true;
    }
    bool set_attitude(const plane::flight_control::AttitudeSetpoint&, std::string&) override {
        ++setpoint_calls;
        return true;
    }
    bool get_cached_flight_control_params(plane::flight_control::FlightControlParams&, std::string&) const override {
        return false;
    }
    std::optional<plane::flight_control::TerminalGuidanceStatus> terminal_guidance_status() const override {
        return plane::flight_control::TerminalGuidanceStatus{
            false, 0, plane::flight_control::TerminalGuidanceState::NotStarted, 1,
            std::chrono::steady_clock::now()};
    }
    bool stop_terminal_guidance(std::string&) override {
        ++stop_terminal_calls;
        return false;
    }
    void clear_offboard() override { ++clear_calls; }
    std::string link_state() const override { return "connected"; }
    plane::flight_control::FlightStatus flight_status() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (status_.flight_mode == "Takeoff") {
            takeoff_observed_ = true;
            changed_.notify_all();
        }
        return status_;
    }

    std::atomic<int> setpoint_calls{0};
    std::atomic<int> clear_calls{0};
    std::atomic<int> stop_terminal_calls{0};

   private:
    bool wait_for_release(std::string& error) {
        std::unique_lock<std::mutex> lock(mutex_);
        entered_ = true;
        changed_.notify_all();
        changed_.wait(lock, [&] { return released_; });
        if (!action_succeeds_) {
            error = "模拟飞控回执失败";
        }
        return action_succeeds_;
    }

    plane::flight_control::FlightStatus status_;
    mutable std::mutex mutex_;
    mutable std::condition_variable changed_;
    bool entered_ = false;
    bool released_ = false;
    bool action_succeeds_ = false;
    mutable bool takeoff_observed_ = false;
};

class FakeStateStore final : public plane::state::StateStoreApi {
   public:
    FakeStateStore() {
        value.geoPos.latitude = 30.0;
        value.geoPos.longitude = 120.0;
        value.geoPos.altitude = 50.0F;
        value.startPos = value.geoPos;
        value.yaw_deg = 0.0F;
    }

    plane::common::VehicleState own_state() const override { return value; }
    std::vector<plane::common::VehicleState> peer_states() const override { return {}; }
    bool peer_state(const std::string&, plane::common::VehicleState&) const override { return false; }
    plane::state::GcsLinkState gcs_link() const override { return {}; }
    void update_own_state(const plane::common::VehicleState& state) override { value = state; }
    void update_peer_state(const plane::common::VehicleState&) override {}
    void set_gcs_link_connected(bool) override {}

    plane::common::VehicleState value;
};

class FakeSystemParam final : public plane::core::SystemParamApi {
   public:
    plane::common::SystemParam current() const override {
        plane::common::SystemParam result;
        result.safeHeight_m = 20.0;
        return result;
    }
};

class FakeCamera final : public plane::camera::CameraControlApi {
   public:
    explicit FakeCamera(const BlockedFlightControl* flight) : flight_(flight) {}

    void submit_command(const plane::common::PodCommand&, std::chrono::steady_clock::time_point) override {}
    std::optional<plane::common::PodState> pod_state() const override { return std::nullopt; }
    void set_task_auto_lock_enabled(bool enabled) override {
        if (enabled) {
            ++enable_calls;
        } else {
            if (flight_->stop_terminal_calls.load() == 0) ++disable_before_first_stop;
            ++disable_calls;
        }
    }

    std::atomic<int> enable_calls{0};
    std::atomic<int> disable_calls{0};
    std::atomic<int> disable_before_first_stop{0};

   private:
    const BlockedFlightControl* flight_;
};

struct TempAlgorithmIni {
    TempAlgorithmIni() {
        char tmpl[] = "/tmp/plane-task-monitor-XXXXXX";
        char* created = mkdtemp(tmpl);
        require(created != nullptr, "创建任务监测测试临时目录失败");
        dir = created;
        seeker_path = dir + "/aisheng-d75.ini";
        midcourse_path = dir + "/midcourse_algorithm.ini";
        {
            std::ofstream seeker(seeker_path);
            seeker << "[seeker]\n"
                      "mount_yaw_deg = 0.0\n"
                      "mount_pitch_deg = 90.0\n"
                      "az_min_deg = -60.0\n"
                      "az_max_deg = 60.0\n"
                      "el_min_deg = -80.0\n"
                      "el_max_deg = 30.0\n"
                      "az_rate_max_deg_s = 60.0\n"
                      "el_rate_max_deg_s = 60.0\n"
                      "state_timeout_s = 0.1\n";
            require(static_cast<bool>(seeker), "写入测试导引头 INI 失败");
        }
        {
            std::ofstream midcourse(midcourse_path);
            midcourse << "[midcourse_algorithm]\n"
                         "max_horizontal_speed_m_s = 20.0\n"
                         "max_climb_speed_m_s = 5.0\n"
                         "max_descent_speed_m_s = 5.0\n"
                         "vehicle_mass_kg = 5.0\n"
                         "max_thrust_n = 269.0\n"
                         "cmd_accel_max_m_s2 = 5.0\n"
                         "target_invalid_grace_s = 3.0\n"
                         "control_output_mode = Velocity\n"
                         "hover_brake_accel_m_s2 = 5.0\n"
                         "yaw_mode = 1\n"
                         "yaw_rate_max_deg_s = 30.0\n"
                         "enable_internal_terminal_confirmation = false\n";
            require(static_cast<bool>(midcourse), "写入测试中制导 INI 失败");
        }
    }

    ~TempAlgorithmIni() {
        std::error_code ec;
        std::filesystem::remove_all(dir, ec);
    }

    std::string dir;
    std::string seeker_path;
    std::string midcourse_path;
};

struct Fixture {
    explicit Fixture(bool armed, bool in_air = false)
        : flight(armed, in_air), targets(events, config), camera(&flight),
          engine(events, config, flight, states, params, targets, camera) {
        config.bt_update_rate_hz = 100;
        config.pod_model = "aisheng-d75";
        config.seeker_config_file = ini_files.seeker_path;
        config.midcourse_config_file = ini_files.midcourse_path;
        config.midcourse_target_history_size = 20;
        config.midcourse_target_timeout_ms = 5000;
        events.subscribe<plane::task::TaskEngineResult>(
            plane::task::events::kEngineResult, [this](const plane::task::TaskEngineResult& result) {
                {
                    std::lock_guard<std::mutex> lock(results_mutex);
                    results.push_back(result);
                }
                last_result.store(result.status);
                results_changed.notify_all();
            });
        require(targets.start() && engine.start(), "目标管理或执行引擎启动失败");
    }

    ~Fixture() {
        // 先释放模拟飞控，保证断言异常时也能回收行为树线程。
        flight.release();
        engine.stop();
        targets.stop();
    }

    void start_task(std::uint64_t execution_id, const std::string& track_id) {
        plane::common::TaskInfo task;
        task.taskId = "test-task-" + std::to_string(execution_id);
        task.taskCode = plane::common::TaskCode::AntiUav;
        task.targetTrackId = track_id;
        std::string error;
        require(engine.start(execution_id, task, error), "任务创建失败: " + error);
        require(flight.wait_until_entered(), "行为树未进入模拟飞控等待");
    }

    bool wait_for_result() const {
        const auto deadline = Clock::now() + 2s;
        while (last_result.load() == plane::common::TaskStatus::None && Clock::now() < deadline) {
            std::this_thread::sleep_for(5ms);
        }
        return last_result.load() != plane::common::TaskStatus::None;
    }

    bool wait_for_results(std::size_t count) {
        std::unique_lock<std::mutex> lock(results_mutex);
        return results_changed.wait_for(lock, 2s, [&] { return results.size() >= count; });
    }

    std::vector<plane::task::TaskEngineResult> result_snapshot() {
        std::lock_guard<std::mutex> lock(results_mutex);
        return results;
    }

    plane::core::AppConfig config;
    TempAlgorithmIni ini_files;
    plane::core::EventBus events;
    BlockedFlightControl flight;
    FakeStateStore states;
    FakeSystemParam params;
    plane::target::TargetStore targets;
    FakeCamera camera;
    plane::task::TaskExecutionEngine engine;
    std::atomic<plane::common::TaskStatus> last_result{plane::common::TaskStatus::None};
    std::mutex results_mutex;
    std::condition_variable results_changed;
    std::vector<plane::task::TaskEngineResult> results;
};

class PendingAbort {
   public:
    explicit PendingAbort(Fixture& fixture)
        : fixture_(fixture), result_(promise_.get_future()), worker_([this] {
              try {
                  promise_.set_value(fixture_.engine.abort());
              } catch (...) {
                  promise_.set_exception(std::current_exception());
              }
          }) {}

    ~PendingAbort() {
        fixture_.flight.release();
        if (worker_.joinable()) worker_.join();
    }

    bool waiting() { return result_.wait_for(0ms) == std::future_status::timeout; }

    void finish() {
        fixture_.flight.release();
        require(result_.wait_for(2s) == std::future_status::ready, "释放飞控后中止未完成");
        require(result_.get(), "任务中止失败");
        worker_.join();
    }

   private:
    Fixture& fixture_;
    std::promise<bool> promise_;
    std::future<bool> result_;
    std::thread worker_;
};

void require_periodic_prompts(CapturedLogs& logs, const std::string& track_id) {
    require(logs.wait_for_prompts(track_id, 2), "飞控阻塞期间未持续打印两次目标缺失提示");
    const auto entries = logs.prompts(track_id);
    const auto spacing = entries[1].time - entries[0].time;
    require(spacing >= 1800ms && spacing <= 2800ms, "目标缺失提示没有保持两秒间隔");
}

void arm_wait_and_failure(CapturedLogs& logs) {
    Fixture fixture(false);
    const std::string track_id = "blocked-arm-target";
    const auto started_at = Clock::now();
    fixture.start_task(1, track_id);
    require_periodic_prompts(logs, track_id);
    require(Clock::now() - started_at >= 3900ms, "解锁等待未覆盖两个完整提示周期");
    fixture.flight.release();
    require(fixture.wait_for_result(), "模拟解锁失败未结束任务");
    require(fixture.last_result.load() == plane::common::TaskStatus::Failed, "解锁失败未上报任务失败");
    require(fixture.flight.stop_terminal_calls.load() > 0 && fixture.camera.disable_calls.load() > 0 &&
                fixture.camera.disable_before_first_stop.load() == 0,
            "AntiUav 清理应先首次下发末制导 Stop，再关闭任务自动锁定");
    const auto count = logs.prompts(track_id).size();
    require(!logs.wait_for_prompts(track_id, count + 1, 2200ms), "任务失败后仍打印目标缺失提示");
}

void takeoff_wait_abort_and_replacement(CapturedLogs& logs) {
    Fixture fixture(true);
    const std::string old_track_id = "blocked-takeoff-target";
    const auto started_at = Clock::now();
    fixture.start_task(2, old_track_id);
    require_periodic_prompts(logs, old_track_id);
    require(Clock::now() - started_at >= 3900ms, "起飞等待未覆盖两个完整提示周期");

    {
        PendingAbort abort(fixture);
        // 给中止调用执行取消监测的机会，飞控回执仍保持阻塞。
        std::this_thread::sleep_for(50ms);
        const auto count = logs.prompts(old_track_id).size();
        require(abort.waiting(), "飞控尚未返回，中止应仍等待行为树退出");
        require(!logs.wait_for_prompts(old_track_id, count + 1, 2200ms),
                "等待行为树退出期间未提前取消目标监测");
        require(abort.waiting(), "模拟飞控等待被意外解除");
        abort.finish();
    }

    const auto old_count = logs.prompts(old_track_id).size();
    const std::string new_track_id = "replacement-target";
    fixture.flight.prepare();
    fixture.start_task(3, new_track_id);
    require(logs.wait_for_prompts(new_track_id, 1, 3200ms), "替换任务未开始监测新航迹");
    require(logs.prompts(old_track_id).size() == old_count, "替换任务后仍监测旧航迹");
    fixture.flight.release();
    require(fixture.engine.abort(), "替换任务中止失败");

    fixture.flight.prepare();
    const int auto_lock_disable_before_command = fixture.camera.disable_calls.load();
    plane::common::Command command;
    command.commandId = "independent-takeoff";
    command.type = plane::common::CommandType::Takeoff;
    command.takeoffHeight_m = 20.0F;
    std::string error;
    require(fixture.engine.start_command(4, command, error), "独立指令创建失败: " + error);
    require(fixture.flight.wait_until_entered(), "独立指令未进入模拟飞控等待");
    const auto prompt_count = logs.total_prompts();
    require(!logs.wait_for_total_prompts(prompt_count + 1, 2200ms), "独立指令仍保留任务目标监测");
    require(logs.prompts(old_track_id).size() == old_count, "独立指令重新启用了旧航迹监测");
    fixture.flight.release();
    require(fixture.engine.abort(), "独立指令中止失败");
    require(fixture.camera.disable_calls.load() == auto_lock_disable_before_command,
            "独立指令清理不应改动 AntiUav 自动锁定状态");
}

void takeoff_history_is_ready_on_midcourse_entry() {
    Fixture fixture(true);
    const std::string track_id = "takeoff-history-target";
    fixture.start_task(5, track_id);
    for (int index = 0; index < 20; ++index) {
        plane::common::GcsTarget target;
        target.trackId = track_id;
        target.timestamp_ms = 2000 + index;
        target.geoPos.latitude = 30.01 + static_cast<double>(index) * 0.00001;
        target.geoPos.longitude = 120.0;
        target.geoPos.altitude = 50.0F;
        fixture.events.publish(plane::communication::events::kGcsTargetReceived, target);
    }

    fixture.flight.release_takeoff_successfully();
    require(fixture.flight.wait_until_takeoff_observed(), "起飞成功后未观测到 Takeoff 模式");
    fixture.flight.finish_takeoff();
    const auto deadline = Clock::now() + 2s;
    while (fixture.flight.setpoint_calls.load() == 0 && Clock::now() < deadline) {
        std::this_thread::sleep_for(5ms);
    }
    require(fixture.flight.setpoint_calls.load() > 0,
            "起飞期间已收齐 20 帧，但进入 Midcourse 后未立即初始化并下发控制");
    require(!fixture.wait_for_result(), "进入中制导并下发控制后任务不应自行结束");
    require(fixture.engine.abort(), "起飞历史就绪场景无法中止任务");
}

void first_target_gates_midcourse(CapturedLogs& logs) {
    Fixture fixture(true, true);
    const std::string track_id = "gated-target";
    auto publish_target = [&](const std::string& id, std::int64_t timestamp_ms) {
        plane::common::GcsTarget target;
        target.trackId = id;
        target.timestamp_ms = timestamp_ms;
        target.geoPos.latitude = 30.0;
        target.geoPos.longitude = 120.0;
        target.geoPos.altitude = 50.0F;
        fixture.events.publish(plane::communication::events::kGcsTargetReceived, target);
    };

    publish_target(track_id, 999);
    plane::common::TaskInfo task;
    task.taskId = "first-target-gate";
    task.taskCode = plane::common::TaskCode::AntiUav;
    task.targetTrackId = track_id;
    std::string error;
    const auto wait_progress_count = logs.count_containing("currentNode=WaitTarget");
    const auto session_count = logs.count_containing("中制导会话启动:");
    require(fixture.engine.start(6, task, error), "首帧门控任务创建失败: " + error);
    require(logs.wait_for_count("currentNode=WaitTarget", wait_progress_count + 1),
            "零帧时未停留在 WaitTarget");
    require(logs.count_containing("中制导会话启动:") == session_count && fixture.flight.setpoint_calls.load() == 0,
            "任务前缓存使零帧任务提前进入中制导或下发控制");

    publish_target("other-target", 1000);
    std::this_thread::sleep_for(50ms);
    require(logs.count_containing("中制导会话启动:") == session_count,
            "其他航迹更新使指定目标任务提前进入中制导");

    publish_target(track_id, 1000);
    require(logs.wait_for_count("中制导会话启动:", session_count + 1),
            "本次任务首帧到达后未进入 Midcourse");
    require(logs.contains("任务执行进度: currentBehaviorTree=AntiUav currentNode=Midcourse"),
            "首帧到达后未上报 Midcourse 进度");
    require(fixture.flight.setpoint_calls.load() == 0, "仅一帧历史时不应初始化算法或下发控制");
    require(fixture.engine.abort(), "首帧门控场景无法中止任务");
}

void stale_first_target_waits_for_fresh_update(CapturedLogs& logs) {
    Fixture fixture(true);
    fixture.config.midcourse_target_timeout_ms = 100;
    const std::string track_id = "stale-first-target";
    fixture.start_task(9, track_id);

    plane::common::GcsTarget target;
    target.trackId = track_id;
    target.timestamp_ms = 1000;
    target.geoPos.latitude = 30.0;
    target.geoPos.longitude = 120.0;
    target.geoPos.altitude = 50.0F;
    fixture.events.publish(plane::communication::events::kGcsTargetReceived, target);
    std::this_thread::sleep_for(150ms);

    const auto wait_progress_count = logs.count_containing("currentNode=WaitTarget");
    const auto session_count = logs.count_containing("中制导会话启动:");
    fixture.flight.release_takeoff_successfully();
    require(fixture.flight.wait_until_takeoff_observed(), "陈旧首帧场景未观测到 Takeoff 模式");
    fixture.flight.finish_takeoff();
    require(logs.wait_for_count("currentNode=WaitTarget", wait_progress_count + 1),
            "陈旧首帧场景未进入 WaitTarget");
    std::this_thread::sleep_for(30ms);
    require(logs.count_containing("中制导会话启动:") == session_count,
            "陈旧首帧错误放行进入 Midcourse");

    target.timestamp_ms = 1001;
    fixture.events.publish(plane::communication::events::kGcsTargetReceived, target);
    require(logs.wait_for_count("中制导会话启动:", session_count + 1),
            "新鲜目标更新未使 WaitTarget 放行");
    require(fixture.engine.abort(), "陈旧首帧恢复场景无法中止任务");
}

void automatic_target_requires_unique_candidate(CapturedLogs& logs) {
    auto publish_target = [](Fixture& fixture, const std::string& id, std::int64_t timestamp_ms) {
        plane::common::GcsTarget target;
        target.trackId = id;
        target.timestamp_ms = timestamp_ms;
        target.geoPos.latitude = 30.0;
        target.geoPos.longitude = 120.0;
        target.geoPos.altitude = 50.0F;
        fixture.events.publish(plane::communication::events::kGcsTargetReceived, target);
    };
    {
        Fixture fixture(true, true);
        publish_target(fixture, "old-target", 999);
        plane::common::TaskInfo task;
        task.taskId = "automatic-unique-target";
        task.taskCode = plane::common::TaskCode::AntiUav;
        std::string error;
        const auto session_count = logs.count_containing("中制导会话启动:");
        require(fixture.engine.start(7, task, error), "自动目标任务创建失败: " + error);
        publish_target(fixture, "new-target", 1000);
        require(logs.wait_for_count("中制导会话启动:", session_count + 1),
                "自动目标未锁定本次任务唯一候选");
        require(logs.contains("中制导自动锁定唯一靶机目标: trackId=new-target"),
                "自动目标锁定结果不正确");
        require(fixture.engine.abort(), "自动唯一目标场景无法中止任务");
    }
    {
        Fixture fixture(true);
        const auto session_count = logs.count_containing("中制导会话启动:");
        fixture.start_task(8, "");
        publish_target(fixture, "target-a", 1000);
        publish_target(fixture, "target-b", 1000);
        fixture.flight.release_takeoff_successfully();
        require(fixture.flight.wait_until_takeoff_observed(), "自动多目标场景未观测到 Takeoff 模式");
        fixture.flight.finish_takeoff();
        require(fixture.wait_for_result(), "自动多目标未结束任务");
        const auto results = fixture.result_snapshot();
        require(results.size() == 1 && results[0].currentNode == "WaitTarget" &&
                    results[0].detail.find("本次任务有效靶机目标数不为 1") != std::string::npos,
                "自动多目标未在 WaitTarget 明确失败");
        require(logs.count_containing("中制导会话启动:") == session_count &&
                    fixture.flight.setpoint_calls.load() == 0,
                "自动多目标错误进入中制导或下发控制");
    }
}

void wait_target_missing_failure_and_restart(CapturedLogs& logs) {
    Fixture fixture(true, true);
    fixture.config.midcourse_target_timeout_ms = 100;
    const std::string track_id = "missing-midcourse-target";
    plane::common::TaskInfo task;
    task.taskId = "midcourse-timeout-task";
    task.taskCode = plane::common::TaskCode::AntiUav;
    task.targetTrackId = track_id;

    std::string error;
    const auto started_at = Clock::now();
    const auto clear_calls_before = fixture.flight.clear_calls.load();
    const auto session_count = logs.count_containing("中制导会话启动:");
    require(fixture.engine.start(10, task, error), "中制导超时任务创建失败: " + error);
    require(fixture.wait_for_results(1), "WaitTarget 未收到目标时未按配置超时结束");
    require(Clock::now() - started_at >= 100ms, "WaitTarget 首帧超时早于配置阈值");
    const auto results = fixture.result_snapshot();
    require(results.size() == 1 && results[0].execution_id == 10 &&
                results[0].status == plane::common::TaskStatus::Failed &&
                results[0].currentBehaviorTree == "AntiUav" && results[0].currentNode == "WaitTarget",
            "首帧超时未上报一次关联当前执行和 WaitTarget 的任务失败");
    require(results[0].detail.find("等待中制导首帧雷达信息超时") != std::string::npos &&
                results[0].detail.find("trackId=" + track_id) != std::string::npos &&
                results[0].detail.find("target_timeout_ms=100") != std::string::npos &&
                results[0].detail.find("从未收到") != std::string::npos,
            "首帧超时详情遗漏目标、配置阈值或从未收到的原因");
    require(logs.count_containing("中制导会话启动:") == session_count,
            "零帧任务仍创建了中制导会话");
    require(fixture.flight.clear_calls.load() == clear_calls_before + 1 &&
                fixture.flight.setpoint_calls.load() == 0,
            "初始化前目标超时未清理 Offboard 或仍下发了控制设定值");

    const auto prompt_count = logs.prompts(track_id).size();
    require(!logs.wait_for_prompts(track_id, prompt_count + 1, 2200ms),
            "目标超时失败后未取消目标需求，仍输出缺失提示");
    for (int index = 0; index < 20; ++index) {
        plane::common::GcsTarget target;
        target.trackId = track_id;
        target.timestamp_ms = 1000 + index;
        target.geoPos.latitude = 30.0;
        target.geoPos.longitude = 120.0;
        target.geoPos.altitude = 50.0F;
        fixture.events.publish(plane::communication::events::kGcsTargetReceived, target);
    }
    require(fixture.targets.gcs_target_history(track_id).size() == 20, "迟到目标未被真实目标缓存接受");
    std::this_thread::sleep_for(150ms);
    require(fixture.result_snapshot().size() == 1 && fixture.flight.setpoint_calls.load() == 0 &&
                fixture.flight.clear_calls.load() == clear_calls_before + 1,
            "迟到目标恢复了已结束的任务或重复上报失败");

    // 与调度器相同，先回收结束的执行线程，再接收新任务。
    require(fixture.engine.abort(), "目标超时后无法回收旧任务");
    task.taskId = "midcourse-after-timeout";
    task.targetTrackId = "new-midcourse-target";
    const auto restarted_at = Clock::now();
    require(fixture.engine.start(11, task, error), "目标超时后不能启动新任务: " + error);
    require(fixture.wait_for_results(2), "新任务未开始独立的目标超时监测");
    const auto restarted_results = fixture.result_snapshot();
    require(Clock::now() - restarted_at >= 100ms && restarted_results.size() == 2 &&
                restarted_results[1].execution_id == 11 &&
                restarted_results[1].status == plane::common::TaskStatus::Failed &&
                restarted_results[1].currentBehaviorTree == "AntiUav" &&
                restarted_results[1].currentNode == "WaitTarget" &&
                restarted_results[1].detail.find("trackId=new-midcourse-target") != std::string::npos,
            "新任务沿用了旧任务的超时结果、目标或计时起点");
}

void seeded_task_history_starts_midcourse_without_waiting() {
    // 场景 1：飞机已在空中，TaskInfo 随带 20 帧 targetHistory 时应直接通过 WaitTarget 并立即输出 Offboard 设定值。
    {
        Fixture fixture(true, true);
        const std::string track_id = "seeded-airborne-target";
        plane::common::TaskInfo task;
        task.taskId = "seeded-airborne";
        task.taskCode = plane::common::TaskCode::AntiUav;
        task.targetTrackId = track_id;
        task.taskAction = plane::common::TaskAction::Start;
        for (int index = 0; index < 20; ++index) {
            plane::common::GcsTarget target;
            target.trackId = track_id;
            target.timestamp_ms = 5000 + index * 500;
            target.geoPos.latitude = 30.01 + static_cast<double>(index) * 0.00001;
            target.geoPos.longitude = 120.0;
            target.geoPos.altitude = 50.0F;
            task.targetHistory.push_back(target);
        }
        std::string error;
        require(fixture.engine.start(12, task, error), "携带 20 帧历史的反无任务启动失败: " + error);
        const auto deadline = Clock::now() + 2s;
        while ((fixture.flight.setpoint_calls.load() == 0 || !fixture.engine.midcourse_state().has_value()) &&
               Clock::now() < deadline) {
            std::this_thread::sleep_for(5ms);
        }
        require(fixture.flight.setpoint_calls.load() > 0,
                "空中携带 20 帧预置历史启动任务后未立即进入中制导并下发控制");
        const auto airborne_state = fixture.engine.midcourse_state();
        require(airborne_state.has_value() && airborne_state->taskId == task.taskId,
                "空中中制导快照缺失或 taskId 不匹配");
        require(!fixture.wait_for_result(), "预置历史中制导运行期间不应自行结束");
        require(fixture.engine.abort(), "预置历史空中场景无法中止任务");
        require(!fixture.engine.midcourse_state().has_value(), "中止任务后 MidcourseState 快照应清空");
    }

    // 场景 2：地面起飞，TaskInfo 随带 10 帧 + 起飞期间收到 10 帧，起飞完成后应立即初始化中制导。
    {
        Fixture fixture(true, false);
        const std::string track_id = "seeded-takeoff-target";
        plane::common::TaskInfo task;
        task.taskId = "seeded-takeoff";
        task.taskCode = plane::common::TaskCode::AntiUav;
        task.targetTrackId = track_id;
        task.taskAction = plane::common::TaskAction::Start;
        for (int index = 0; index < 10; ++index) {
            plane::common::GcsTarget target;
            target.trackId = track_id;
            target.timestamp_ms = 10000 + index * 500;
            target.geoPos.latitude = 30.01 + static_cast<double>(index) * 0.00001;
            target.geoPos.longitude = 120.0;
            target.geoPos.altitude = 50.0F;
            task.targetHistory.push_back(target);
        }
        std::string error;
        require(fixture.engine.start(13, task, error), "携带 10 帧历史的地面反无任务启动失败: " + error);
        require(fixture.flight.wait_until_entered(), "地面任务未进入起飞等待");
        for (int index = 10; index < 20; ++index) {
            plane::common::GcsTarget target;
            target.trackId = track_id;
            target.timestamp_ms = 10000 + index * 500;
            target.geoPos.latitude = 30.01 + static_cast<double>(index) * 0.00001;
            target.geoPos.longitude = 120.0;
            target.geoPos.altitude = 50.0F;
            fixture.events.publish(plane::communication::events::kGcsTargetReceived, target);
        }
        fixture.flight.release_takeoff_successfully();
        require(fixture.flight.wait_until_takeoff_observed(), "起飞成功后未观测到 Takeoff 模式");
        fixture.flight.finish_takeoff();
        const auto deadline = Clock::now() + 2s;
        while ((fixture.flight.setpoint_calls.load() == 0 || !fixture.engine.midcourse_state().has_value()) &&
               Clock::now() < deadline) {
            std::this_thread::sleep_for(5ms);
        }
        require(fixture.flight.setpoint_calls.load() > 0,
                "预置 10 帧加起飞期 10 帧凑齐 20 帧后未立即初始化中制导并下发控制");
        const auto takeoff_state = fixture.engine.midcourse_state();
        require(takeoff_state.has_value() && takeoff_state->taskId == task.taskId,
                "起飞衔接中制导快照缺失或 taskId 不匹配");
        require(!fixture.wait_for_result(), "地面起飞衔接中制导期间不应自行结束");
        require(fixture.engine.abort(), "预置历史起飞场景无法中止任务");
        require(!fixture.engine.midcourse_state().has_value(), "中止任务后 MidcourseState 快照应清空");
    }
}

}  // namespace

int main() {
    const auto logs = std::make_shared<CapturedLogs>();
    const auto logger = std::make_shared<spdlog::logger>("task-target-monitor-test", logs);
    logger->set_level(spdlog::level::info);
    spdlog::set_default_logger(logger);
    try {
        arm_wait_and_failure(*logs);
        takeoff_wait_abort_and_replacement(*logs);
        takeoff_history_is_ready_on_midcourse_entry();
        seeded_task_history_starts_midcourse_without_waiting();
        first_target_gates_midcourse(*logs);
        stale_first_target_waits_for_fresh_update(*logs);
        automatic_target_requires_unique_candidate(*logs);
        wait_target_missing_failure_and_restart(*logs);
    } catch (const std::exception& error) {
        spdlog::set_default_logger(spdlog::stderr_color_mt("task-target-monitor-error"));
        SPDLOG_ERROR("任务目标监测测试失败: {}", error.what());
        return 1;
    }
    return 0;
}

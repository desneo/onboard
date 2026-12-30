#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "camera/camera_control_module.h"
#include "camera/pod_driver.h"
#include "camera/pod_frame_forwarder.h"
#include "communication/communication_events.h"
#include "target/target_store.h"

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

class FakePod final : public plane::camera::PodDriver {
   public:
    explicit FakePod(bool movable = true) : movable(movable) {}

    plane::common::SeekerType seeker_type() const override {
        return movable ? plane::common::SeekerType::TwoAxisGimbal : plane::common::SeekerType::Strapdown;
    }
    bool start(std::string&) override { return true; }
    std::optional<plane::camera::PodTelemetry> tick(Clock::time_point) override {
        std::lock_guard<std::mutex> lock(mutex);
        if (pending_ticks > 0) {
            --pending_ticks;
            ++flushed_ticks;
            if (pending_ticks == 0) {
                pending_tx_completed = true;
            }
        }
        if (!telemetry_enabled) return std::nullopt;
        plane::camera::PodTelemetry telemetry;
        telemetry.fields.emplace("俯仰角（°）", 5.0);
        telemetry.auto_lock_enabled = auto_lock_enabled;
        telemetry.tracking_valid = tracking_valid;
        telemetry.gimbal = plane::camera::PodGimbalTelemetry{7.0, 5.0, 1.5, -2.5, std::nullopt, std::nullopt};
        return telemetry;
    }
    bool apply(const plane::common::PodCommand& command, Clock::time_point, std::string& error) override {
        std::lock_guard<std::mutex> lock(mutex);
        applied.push_back(command.type);
        applied_commands.push_back(command);
        if (failed.count(command.type) != 0) {
            error = failure;
            return false;
        }
        if (command.type == plane::common::PodCommandType::AutoLockTarget && auto_lock_pending_ticks > 0) {
            pending_ticks = auto_lock_pending_ticks;
        }
        if (command.type == plane::common::PodCommandType::UnlockTarget && unlock_needs_flush) {
            pending_ticks = 2;
        }
        if (command.type == plane::common::PodCommandType::SetRate) {
            if (command.pitchRate_deg_s != 0.0 || command.yawRate_deg_s != 0.0) {
                ++moving;
            } else {
                ++stops;
            }
        }
        return true;
    }
    bool apply_task_angles(double yaw_deg, double pitch_deg, Clock::time_point now, std::string& error) override {
        {
            std::lock_guard<std::mutex> lock(mutex);
            ++task_angle_calls;
        }
        plane::common::PodCommand command;
        command.type = plane::common::PodCommandType::SetAngles;
        command.yaw_deg = yaw_deg;
        command.pitch_deg = pitch_deg;
        return apply(command, now, error);
    }
    bool has_pending_commands() const override {
        std::lock_guard<std::mutex> lock(mutex);
        return pending_ticks > 0;
    }
    bool consume_pending_tx_completed() override {
        std::lock_guard<std::mutex> lock(mutex);
        const bool completed = pending_tx_completed;
        pending_tx_completed = false;
        return completed;
    }
    void stop() override {}

    mutable std::mutex mutex;
    bool movable = true;
    bool telemetry_enabled = true;
    bool unlock_needs_flush = false;
    int auto_lock_pending_ticks = 0;
    int pending_ticks = 0;
    int flushed_ticks = 0;
    bool pending_tx_completed = false;
    std::optional<bool> auto_lock_enabled = false;
    bool tracking_valid = false;
    int moving = 0;
    int stops = 0;
    int task_angle_calls = 0;
    std::vector<plane::common::PodCommandType> applied;
    std::vector<plane::common::PodCommand> applied_commands;
    std::set<plane::common::PodCommandType> failed;
    std::string failure = "模拟吊舱拒绝指令";
};

int count_applied(FakePod& pod, plane::common::PodCommandType type) {
    std::lock_guard<std::mutex> lock(pod.mutex);
    return static_cast<int>(std::count(pod.applied.begin(), pod.applied.end(), type));
}

void set_auto_lock_feedback(FakePod& pod, std::optional<bool> enabled, bool tracking) {
    std::lock_guard<std::mutex> lock(pod.mutex);
    pod.auto_lock_enabled = enabled;
    pod.tracking_valid = tracking;
}

template <typename Predicate>
bool wait_for(Predicate predicate, Clock::duration timeout = 1500ms) {
    const auto end = Clock::now() + timeout;
    while (!predicate()) {
        if (Clock::now() >= end) return false;
        std::this_thread::sleep_for(5ms);
    }
    return true;
}

}  // namespace

int main() {
    plane::core::EventBus event_bus;
    plane::core::AppConfig config;
    config.midcourse_target_history_size = 20;
    plane::target::TargetStore targets(event_bus, config);
    if (!targets.init() || !targets.start()) return 1;

    plane::common::GcsTarget target;
    target.trackId = "test-target";
    for (int index = 0; index < 21; ++index) {
        target.timestamp_ms = 1000 + index * 1000;
        target.geoPos.altitude = static_cast<float>(index);
        event_bus.publish(plane::communication::events::kGcsTargetReceived, target);
    }
    plane::common::GcsTarget latest;
    if (!targets.gcs_target(target.trackId, latest) || latest.geoPos.altitude != 20.0F) return 2;
    const auto history = targets.gcs_target_history(target.trackId);
    if (history.size() != 20 || history.front().geoPos.altitude != 1.0F ||
        history.back().geoPos.altitude != 20.0F)
        return 3;
    if (targets.gcs_target("missing", latest) || targets.gcs_targets().size() != 1) return 4;

    target.timestamp_ms = latest.timestamp_ms;
    target.geoPos.altitude = 99.0F;
    event_bus.publish(plane::communication::events::kGcsTargetReceived, target);
    if (!targets.gcs_target(target.trackId, latest) || latest.geoPos.altitude != 20.0F ||
        targets.gcs_target_history(target.trackId).size() != 20)
        return 5;

    targets.stop();
    if (!targets.gcs_targets().empty() || !targets.gcs_target_history(target.trackId).empty()) return 10;

    plane::camera::CameraControlModule disabled(config);
    if (!disabled.init() || !disabled.start() || disabled.pod_state()) return 11;
    config.pod_model = "aisheng-d75";
    auto fake = std::make_unique<FakePod>();
    auto* pod = fake.get();
    plane::camera::CameraControlModule camera(config, std::move(fake));
    if (!camera.init() || !camera.start()) return 12;
    if (!wait_for([&] { return camera.pod_state()->connected; })) return 13;
    const auto connected = camera.pod_state();
    if (connected->seekerType != plane::common::SeekerType::TwoAxisGimbal || connected->planeId != config.plane_id ||
        connected->timestamp_ms <= 0 || !connected->fields.count("俯仰角（°）")) {
        return 14;
    }
    const auto gimbal = camera.gimbal_state();
    if (!gimbal || gimbal->yaw_deg != 7.0 || gimbal->pitch_deg != 5.0 ||
        gimbal->yaw_rate_deg_s != 1.5 || gimbal->pitch_rate_deg_s != -2.5 ||
        gimbal->timestamp_ms <= 0) {
        return 60;
    }

    camera.begin_task_gimbal_control();
    if (camera.tracking_valid()) return 66;
    if (!camera.set_task_gimbal_angles(plane::camera::TaskGimbalAngles{10.0, -6.0}) ||
        !camera.set_task_gimbal_angles(plane::camera::TaskGimbalAngles{12.0, -8.0}) ||
        !wait_for([&] {
            std::lock_guard<std::mutex> lock(pod->mutex);
            return pod->task_angle_calls >= 1 && !pod->applied_commands.empty() &&
                   pod->applied_commands.back().type == plane::common::PodCommandType::SetAngles &&
                   pod->applied_commands.back().yaw_deg == 12.0 && pod->applied_commands.back().pitch_deg == -8.0;
        })) {
        return 61;
    }
    // 导引头处于有效跟踪状态时，任务角度下发被静默拦截且不误判人工接管；丢目标后恢复下发。
    set_auto_lock_feedback(*pod, true, true);
    if (!wait_for([&] { return camera.tracking_valid(); })) return 67;
    int task_angles_while_tracking = 0;
    {
        std::lock_guard<std::mutex> lock(pod->mutex);
        task_angles_while_tracking = pod->task_angle_calls;
    }
    if (!camera.set_task_gimbal_angles(plane::camera::TaskGimbalAngles{13.0, -7.0})) return 68;
    std::this_thread::sleep_for(80ms);
    {
        std::lock_guard<std::mutex> lock(pod->mutex);
        if (pod->task_angle_calls != task_angles_while_tracking) return 69;
    }
    set_auto_lock_feedback(*pod, true, false);
    if (!wait_for([&] { return !camera.tracking_valid(); })) return 70;
    if (!camera.set_task_gimbal_angles(plane::camera::TaskGimbalAngles{13.5, -7.5}) ||
        !wait_for([&] {
            std::lock_guard<std::mutex> lock(pod->mutex);
            return pod->task_angle_calls > task_angles_while_tracking &&
                   pod->applied_commands.back().type == plane::common::PodCommandType::SetAngles &&
                   pod->applied_commands.back().yaw_deg == 13.5 && pod->applied_commands.back().pitch_deg == -7.5;
        })) {
        return 71;
    }
    set_auto_lock_feedback(*pod, false, false);
    camera.set_task_gimbal_angles(std::nullopt);

    plane::common::PodCommand manual_angles;
    manual_angles.type = plane::common::PodCommandType::SetAngles;
    manual_angles.yaw_deg = 2.0;
    manual_angles.pitch_deg = 3.0;
    const auto before_manual_angles = count_applied(*pod, plane::common::PodCommandType::SetAngles);
    camera.submit_command(manual_angles, Clock::now());
    if (camera.set_task_gimbal_angles(plane::camera::TaskGimbalAngles{14.0, -9.0}) ||
        !wait_for([&] {
            return count_applied(*pod, plane::common::PodCommandType::SetAngles) > before_manual_angles;
        })) {
        return 63;
    }
    camera.end_task_gimbal_control();
    if (camera.set_task_gimbal_angles(plane::camera::TaskGimbalAngles{14.0, -9.0})) return 64;

    camera.begin_task_gimbal_control();
    plane::common::PodCommand detection_during_task;
    detection_during_task.type = plane::common::PodCommandType::EnableDetection;
    camera.submit_command(detection_during_task, Clock::now());
    const auto before_resumed_task_angles = count_applied(*pod, plane::common::PodCommandType::SetAngles);
    if (!camera.set_task_gimbal_angles(plane::camera::TaskGimbalAngles{15.0, -10.0}) ||
        !wait_for([&] {
            return count_applied(*pod, plane::common::PodCommandType::SetAngles) > before_resumed_task_angles;
        })) {
        return 65;
    }
    camera.end_task_gimbal_control();

    plane::common::PodCommand rate;
    rate.pitchRate_deg_s = 5.0;
    rate.yawRate_deg_s = -4.0;
    camera.submit_command(rate, Clock::now() - 1s);
    std::this_thread::sleep_for(40ms);
    {
        std::lock_guard<std::mutex> lock(pod->mutex);
        if (pod->moving || pod->stops) return 15;
    }
    camera.submit_command(rate, Clock::now());
    if (!wait_for([&] {
            std::lock_guard<std::mutex> lock(pod->mutex);
            return pod->moving > 0;
        })) return 16;
    camera.submit_command({}, Clock::now());
    if (!wait_for([&] {
            std::lock_guard<std::mutex> lock(pod->mutex);
            return pod->stops == 1;
        }, 200ms)) return 17;

    camera.submit_command(rate, Clock::now());
    if (!wait_for([&] {
            std::lock_guard<std::mutex> lock(pod->mutex);
            return pod->stops == 2 && pod->moving >= 3;
        }, 800ms)) return 18;
    set_auto_lock_feedback(*pod, false, true);
    if (!wait_for([&] { return camera.tracking_valid(); })) return 72;
    int movement_count = 0;
    {
        std::lock_guard<std::mutex> lock(pod->mutex);
        pod->telemetry_enabled = false;
        movement_count = pod->moving;
    }
    if (!wait_for([&] { return !camera.pod_state()->connected; }) || !camera.pod_state()->fields.empty() ||
        camera.gimbal_state() || camera.tracking_valid())
        return 19;
    set_auto_lock_feedback(*pod, false, false);
    camera.submit_command(rate, Clock::now());
    if (!wait_for([&] { return camera.pod_state()->fields.count("控制提示") != 0; })) return 20;
    {
        std::lock_guard<std::mutex> lock(pod->mutex);
        pod->telemetry_enabled = true;
    }
    if (!wait_for([&] { return camera.pod_state()->connected; })) return 21;

    int before_detection = 0;
    {
        std::lock_guard<std::mutex> lock(pod->mutex);
        before_detection = pod->moving;
    }
    camera.submit_command(rate, Clock::now());
    if (!wait_for([&] {
            std::lock_guard<std::mutex> lock(pod->mutex);
            return pod->moving > before_detection;
        })) {
        return 22;
    }
    plane::common::PodCommand detection;
    detection.type = plane::common::PodCommandType::EnableDetection;
    const auto enabled_detection_count = count_applied(*pod, detection.type);
    camera.submit_command(detection, Clock::now());
    if (!wait_for([&] { return count_applied(*pod, detection.type) > enabled_detection_count; })) return 23;
    int after_detection = 0;
    {
        std::lock_guard<std::mutex> lock(pod->mutex);
        after_detection = pod->moving;
    }
    if (!wait_for([&] {
            std::lock_guard<std::mutex> lock(pod->mutex);
            return pod->moving > after_detection;
        }, 250ms)) {
        return 24;
    }

    detection.type = plane::common::PodCommandType::DisableDetection;
    camera.submit_command(detection, Clock::now());
    if (!wait_for([&] { return count_applied(*pod, detection.type) == 1; })) return 25;
    int after_detection_disabled = 0;
    {
        std::lock_guard<std::mutex> lock(pod->mutex);
        after_detection_disabled = pod->moving;
    }
    if (!wait_for([&] {
            std::lock_guard<std::mutex> lock(pod->mutex);
            return pod->moving > after_detection_disabled;
        }, 250ms)) {
        return 26;
    }

    plane::common::PodCommand lock_target;
    lock_target.type = plane::common::PodCommandType::LockClickTarget;
    lock_target.targetX = 0.5;
    lock_target.targetY = 0.5;
    const auto stops_rate = [&](const plane::common::PodCommand& command) {
        int before_rate = 0;
        {
            std::lock_guard<std::mutex> lock(pod->mutex);
            before_rate = pod->moving;
        }
        camera.submit_command(rate, Clock::now());
        if (!wait_for([&] {
                std::lock_guard<std::mutex> lock(pod->mutex);
                return pod->moving > before_rate;
            })) {
            return false;
        }
        camera.submit_command(command, Clock::now());
        if (!wait_for([&] { return count_applied(*pod, command.type) == 1; })) return false;
        int after_command = 0;
        {
            std::lock_guard<std::mutex> lock(pod->mutex);
            after_command = pod->moving;
        }
        std::this_thread::sleep_for(180ms);
        std::lock_guard<std::mutex> lock(pod->mutex);
        return pod->moving == after_command;
    };
    if (!stops_rate(lock_target)) return 27;
    if (!stops_rate(plane::common::PodCommand{plane::common::PodCommandType::AutoLockTarget})) return 28;
    if (!stops_rate(plane::common::PodCommand{plane::common::PodCommandType::UnlockTarget})) return 29;
    if (!stops_rate(plane::common::PodCommand{plane::common::PodCommandType::EnableElectricLock})) return 30;
    if (!stops_rate(plane::common::PodCommand{plane::common::PodCommandType::DisableElectricLock})) return 31;
    if (!stops_rate(plane::common::PodCommand{plane::common::PodCommandType::SwitchToWideLens})) return 93;
    if (!stops_rate(plane::common::PodCommand{plane::common::PodCommandType::SwitchToTeleLens})) return 94;

    set_auto_lock_feedback(*pod, false, true);
    auto auto_lock_count = count_applied(*pod, plane::common::PodCommandType::AutoLockTarget);
    camera.set_task_auto_lock_enabled(true);
    if (!wait_for([&] {
            return count_applied(*pod, plane::common::PodCommandType::AutoLockTarget) > auto_lock_count;
        })) {
        return 39;
    }
    auto_lock_count = count_applied(*pod, plane::common::PodCommandType::AutoLockTarget);
    if (!wait_for([&] {
            return count_applied(*pod, plane::common::PodCommandType::AutoLockTarget) > auto_lock_count;
        }, 600ms)) {
        return 40;
    }
    set_auto_lock_feedback(*pod, true, true);
    std::this_thread::sleep_for(80ms);
    auto_lock_count = count_applied(*pod, plane::common::PodCommandType::AutoLockTarget);
    std::this_thread::sleep_for(320ms);
    if (count_applied(*pod, plane::common::PodCommandType::AutoLockTarget) != auto_lock_count) return 41;

    auto unlock_count = count_applied(*pod, plane::common::PodCommandType::UnlockTarget);
    camera.set_task_auto_lock_enabled(false);
    if (!wait_for([&] { return count_applied(*pod, plane::common::PodCommandType::UnlockTarget) > unlock_count; })) {
        return 42;
    }
    set_auto_lock_feedback(*pod, false, true);
    std::this_thread::sleep_for(80ms);
    unlock_count = count_applied(*pod, plane::common::PodCommandType::UnlockTarget);
    std::this_thread::sleep_for(320ms);
    if (count_applied(*pod, plane::common::PodCommandType::UnlockTarget) != unlock_count) return 43;

    camera.set_task_auto_lock_enabled(true);
    if (!wait_for([&] {
            return count_applied(*pod, plane::common::PodCommandType::AutoLockTarget) > auto_lock_count;
        })) {
        return 44;
    }
    set_auto_lock_feedback(*pod, true, false);
    std::this_thread::sleep_for(80ms);
    auto_lock_count = count_applied(*pod, plane::common::PodCommandType::AutoLockTarget);
    set_auto_lock_feedback(*pod, false, false);
    if (!wait_for([&] {
            return count_applied(*pod, plane::common::PodCommandType::AutoLockTarget) > auto_lock_count;
        })) {
        return 45;
    }
    detection.type = plane::common::PodCommandType::DisableDetection;
    const auto disabled_detection_count = count_applied(*pod, detection.type);
    camera.submit_command(detection, Clock::now());
    if (!wait_for([&] { return count_applied(*pod, detection.type) > disabled_detection_count; })) return 46;
    std::this_thread::sleep_for(80ms);
    auto_lock_count = count_applied(*pod, plane::common::PodCommandType::AutoLockTarget);
    std::this_thread::sleep_for(320ms);
    if (count_applied(*pod, plane::common::PodCommandType::AutoLockTarget) != auto_lock_count) return 47;

    camera.set_task_auto_lock_enabled(true);
    if (!wait_for([&] {
            return count_applied(*pod, plane::common::PodCommandType::AutoLockTarget) > auto_lock_count;
        })) {
        return 48;
    }
    unlock_count = count_applied(*pod, plane::common::PodCommandType::UnlockTarget);
    {
        std::lock_guard<std::mutex> lock(pod->mutex);
        pod->unlock_needs_flush = true;
    }
    camera.stop();
    {
        std::lock_guard<std::mutex> lock(pod->mutex);
        if (camera.pod_state()->connected || pod->moving < movement_count || pod->pending_ticks != 0 ||
            pod->flushed_ticks < 2 ||
            static_cast<int>(std::count(pod->applied.begin(), pod->applied.end(),
                                        plane::common::PodCommandType::UnlockTarget)) <= unlock_count) {
            return 32;
        }
    }

    auto fixed = std::make_unique<FakePod>(false);
    auto* fixed_pod = fixed.get();
    fixed_pod->failed.insert(plane::common::PodCommandType::EnableElectricLock);
    fixed_pod->failure = "捷联 A2416A 不支持电锁控制";
    auto fixed_config = config;
    fixed_config.pod_model = "jielian_a2416a";
    plane::camera::CameraControlModule fixed_camera(fixed_config, std::move(fixed));
    if (!fixed_camera.init() || !fixed_camera.start() ||
        !wait_for([&] { return fixed_camera.pod_state()->connected; })) {
        return 33;
    }
    if (fixed_camera.pod_state()->seekerType != plane::common::SeekerType::Strapdown) return 33;
    set_auto_lock_feedback(*fixed_pod, std::nullopt, false);
    {
        std::lock_guard<std::mutex> lock(fixed_pod->mutex);
        fixed_pod->auto_lock_pending_ticks = 18;
    }
    auto_lock_count = count_applied(*fixed_pod, plane::common::PodCommandType::AutoLockTarget);
    fixed_camera.set_task_auto_lock_enabled(true);
    if (!wait_for([&] {
            return count_applied(*fixed_pod, plane::common::PodCommandType::AutoLockTarget) > auto_lock_count;
        })) {
        return 49;
    }
    // 驱动仍有待发节拍帧期间，250 ms 任务重试不得重复打断下发；排空后再经过一个重试周期才重试
    auto_lock_count = count_applied(*fixed_pod, plane::common::PodCommandType::AutoLockTarget);
    std::this_thread::sleep_for(280ms);
    if (count_applied(*fixed_pod, plane::common::PodCommandType::AutoLockTarget) != auto_lock_count) {
        return 49;
    }
    if (!wait_for([&] {
            return count_applied(*fixed_pod, plane::common::PodCommandType::AutoLockTarget) > auto_lock_count;
        }, 1200ms)) {
        return 50;
    }
    {
        std::lock_guard<std::mutex> lock(fixed_pod->mutex);
        fixed_pod->auto_lock_pending_ticks = 0;
        fixed_pod->pending_ticks = 0;
    }
    set_auto_lock_feedback(*fixed_pod, std::nullopt, true);
    std::this_thread::sleep_for(80ms);
    auto_lock_count = count_applied(*fixed_pod, plane::common::PodCommandType::AutoLockTarget);
    std::this_thread::sleep_for(320ms);
    if (count_applied(*fixed_pod, plane::common::PodCommandType::AutoLockTarget) != auto_lock_count) return 51;
    unlock_count = count_applied(*fixed_pod, plane::common::PodCommandType::UnlockTarget);
    fixed_camera.set_task_auto_lock_enabled(false);
    if (!wait_for(
            [&] { return count_applied(*fixed_pod, plane::common::PodCommandType::UnlockTarget) > unlock_count; })) {
        return 52;
    }
    set_auto_lock_feedback(*fixed_pod, std::nullopt, false);
    std::this_thread::sleep_for(80ms);
    unlock_count = count_applied(*fixed_pod, plane::common::PodCommandType::UnlockTarget);
    std::this_thread::sleep_for(320ms);
    if (count_applied(*fixed_pod, plane::common::PodCommandType::UnlockTarget) != unlock_count) return 53;
    fixed_camera.submit_command(plane::common::PodCommand{plane::common::PodCommandType::ZeroPitch}, Clock::now());
    if (!wait_for([&] {
            const auto state = fixed_camera.pod_state();
            const auto hint = state->fields.find("控制提示");
            return hint != state->fields.end() && std::get<std::string>(hint->second) == "该型号不支持机械转向";
        }) ||
        count_applied(*fixed_pod, plane::common::PodCommandType::ZeroPitch) != 0) {
        return 34;
    }
    fixed_camera.submit_command(lock_target, Clock::now());
    if (!wait_for([&] { return count_applied(*fixed_pod, lock_target.type) == 1; })) return 35;
    plane::common::PodCommand electric_lock;
    electric_lock.type = plane::common::PodCommandType::EnableElectricLock;
    fixed_camera.submit_command(electric_lock, Clock::now());
    if (!wait_for([&] {
            const auto state = fixed_camera.pod_state();
            const auto hint = state->fields.find("控制提示");
            return hint != state->fields.end() &&
                   std::get<std::string>(hint->second) == "捷联 A2416A 不支持电锁控制";
        }) ||
        count_applied(*fixed_pod, electric_lock.type) != 1) {
        return 36;
    }
    fixed_camera.stop();

    auto zhongke = std::make_unique<FakePod>();
    auto* zhongke_pod = zhongke.get();
    auto zhongke_config = config;
    zhongke_config.pod_model = "zhongke_d80";
    plane::camera::CameraControlModule zhongke_camera(zhongke_config, std::move(zhongke));
    if (!zhongke_camera.init() || !zhongke_camera.start() ||
        !wait_for([&] { return zhongke_camera.pod_state()->connected; })) {
        return 54;
    }
    set_auto_lock_feedback(*zhongke_pod, true, false);
    auto_lock_count = count_applied(*zhongke_pod, plane::common::PodCommandType::AutoLockTarget);
    zhongke_camera.set_task_auto_lock_enabled(true);
    if (!wait_for([&] {
            return count_applied(*zhongke_pod, plane::common::PodCommandType::AutoLockTarget) > auto_lock_count;
        })) {
        return 55;
    }
    auto_lock_count = count_applied(*zhongke_pod, plane::common::PodCommandType::AutoLockTarget);
    if (!wait_for([&] {
            return count_applied(*zhongke_pod, plane::common::PodCommandType::AutoLockTarget) > auto_lock_count;
        }, 600ms)) {
        return 56;
    }
    set_auto_lock_feedback(*zhongke_pod, std::nullopt, true);
    std::this_thread::sleep_for(80ms);
    auto_lock_count = count_applied(*zhongke_pod, plane::common::PodCommandType::AutoLockTarget);
    std::this_thread::sleep_for(320ms);
    if (count_applied(*zhongke_pod, plane::common::PodCommandType::AutoLockTarget) != auto_lock_count) return 57;
    unlock_count = count_applied(*zhongke_pod, plane::common::PodCommandType::UnlockTarget);
    zhongke_camera.set_task_auto_lock_enabled(false);
    if (!wait_for(
            [&] { return count_applied(*zhongke_pod, plane::common::PodCommandType::UnlockTarget) > unlock_count; })) {
        return 58;
    }
    set_auto_lock_feedback(*zhongke_pod, std::nullopt, false);
    std::this_thread::sleep_for(80ms);
    unlock_count = count_applied(*zhongke_pod, plane::common::PodCommandType::UnlockTarget);
    std::this_thread::sleep_for(320ms);
    if (count_applied(*zhongke_pod, plane::common::PodCommandType::UnlockTarget) != unlock_count) return 59;
    zhongke_camera.stop();

    auto d65 = std::make_unique<FakePod>();
    auto* d65_pod = d65.get();
    auto d65_config = config;
    d65_config.pod_model = "aisheng-d65";
    plane::camera::CameraControlModule d65_camera(d65_config, std::move(d65));
    if (!d65_camera.init() || !d65_camera.start() ||
        !wait_for([&] { return d65_camera.pod_state()->connected; })) {
        return 60;
    }
    set_auto_lock_feedback(*d65_pod, false, true);
    auto_lock_count = count_applied(*d65_pod, plane::common::PodCommandType::AutoLockTarget);
    d65_camera.set_task_auto_lock_enabled(true);
    if (!wait_for([&] {
            return count_applied(*d65_pod, plane::common::PodCommandType::AutoLockTarget) > auto_lock_count;
        })) {
        return 61;
    }
    set_auto_lock_feedback(*d65_pod, true, false);
    std::this_thread::sleep_for(80ms);
    auto_lock_count = count_applied(*d65_pod, plane::common::PodCommandType::AutoLockTarget);
    std::this_thread::sleep_for(320ms);
    if (count_applied(*d65_pod, plane::common::PodCommandType::AutoLockTarget) != auto_lock_count) return 62;
    unlock_count = count_applied(*d65_pod, plane::common::PodCommandType::UnlockTarget);
    d65_camera.set_task_auto_lock_enabled(false);
    if (!wait_for([&] { return count_applied(*d65_pod, plane::common::PodCommandType::UnlockTarget) > unlock_count; })) {
        return 63;
    }
    set_auto_lock_feedback(*d65_pod, false, true);
    std::this_thread::sleep_for(80ms);
    unlock_count = count_applied(*d65_pod, plane::common::PodCommandType::UnlockTarget);
    std::this_thread::sleep_for(320ms);
    if (count_applied(*d65_pod, plane::common::PodCommandType::UnlockTarget) != unlock_count) return 64;
    d65_camera.stop();

    auto unavailable_config = config;
    unavailable_config.pod_local_ip = "192.0.2.1";
    unavailable_config.pod_control_url = "udp://192.0.2.2:8001";
    plane::camera::CameraControlModule unavailable(unavailable_config);
    if (!unavailable.init() || !unavailable.start()) return 37;
    if (!wait_for([&] {
            const auto state = unavailable.pod_state();
            if (!state) return false;
            const auto hint = state->fields.find("控制提示");
            return !state->connected && state->seekerType == plane::common::SeekerType::TwoAxisGimbal &&
                   hint != state->fields.end() &&
                   std::get<std::string>(hint->second).find("吊舱控制无法使用") != std::string::npos;
        })) {
        return 38;
    }
    unavailable.stop();

    auto unknown_model_config = config;
    unknown_model_config.pod_model = "unknown_pod_model";
    unknown_model_config.pod_control_url = "udp://192.0.2.2:8001";
    plane::camera::CameraControlModule unknown_model(unknown_model_config);
    if (!unknown_model.init() || !unknown_model.start()) return 39;
    if (const auto state = unknown_model.pod_state();
        !state || state->connected || state->seekerType != plane::common::SeekerType::Unknown) {
        return 39;
    }
    unknown_model.stop();

    auto unavailable_tcp_config = config;
    unavailable_tcp_config.pod_local_ip = "192.0.2.1";
    unavailable_tcp_config.pod_control_url = "tcp://192.0.2.2:8001";
    plane::camera::CameraControlModule unavailable_tcp(unavailable_tcp_config);
    if (!unavailable_tcp.init() || !unavailable_tcp.start()) return 73;
    if (!wait_for([&] {
            const auto state = unavailable_tcp.pod_state();
            if (!state) return false;
            const auto hint = state->fields.find("控制提示");
            return !state->connected && hint != state->fields.end() &&
                   std::get<std::string>(hint->second).find("吊舱控制无法使用") != std::string::npos;
        })) {
        return 74;
    }
    unavailable_tcp.stop();

    class RawFrameTransport final : public plane::camera::PodTransport {
       public:
        bool is_stream() const override { return false; }
        bool start(std::string&) override { return true; }
        void stop() override {}
        bool send(const plane::camera::PodFrame& frame, std::string&) override {
            std::lock_guard<std::mutex> lock(mutex);
            if (frame.size() > 3) {
                sent_commands.push_back(frame[3]);
            }
            return true;
        }
        bool receive(plane::camera::PodFrame& frame) override {
            std::lock_guard<std::mutex> lock(mutex);
            if (frames.empty()) {
                return false;
            }
            frame = std::move(frames.front());
            frames.pop_front();
            return true;
        }
        void set_rx_notify(std::function<void()> callback) override {
            std::lock_guard<std::mutex> lock(mutex);
            notify = std::move(callback);
        }
        void push(plane::camera::PodFrame frame) {
            std::function<void()> cb;
            {
                std::lock_guard<std::mutex> lock(mutex);
                frames.push_back(std::move(frame));
                cb = notify;
            }
            if (cb) {
                cb();
            }
        }

        std::vector<std::uint8_t> sent_commands_snapshot() {
            std::lock_guard<std::mutex> lock(mutex);
            return sent_commands;
        }

        std::mutex mutex;
        std::deque<plane::camera::PodFrame> frames;
        std::vector<std::uint8_t> sent_commands;
        std::function<void()> notify;
    };

    auto make_aisheng_frame = [](unsigned servo, unsigned mode, bool tracking) {
        plane::camera::PodFrame frame(104, 0);
        frame[0] = 0x55;
        frame[1] = 0xAA;
        frame[2] = 0x68;
        frame[3] = 1;
        frame[4] = static_cast<std::uint8_t>(0x88 | (tracking ? 0x01 : 0x00));
        frame[5] = static_cast<std::uint8_t>(-1200 & 0xFF);
        frame[6] = static_cast<std::uint8_t>((-1200 >> 8) & 0xFF);
        frame[7] = static_cast<std::uint8_t>(750 & 0xFF);
        frame[8] = static_cast<std::uint8_t>((750 >> 8) & 0xFF);
        frame[26] = static_cast<std::uint8_t>((servo & 0x07) << 5);
        frame[76] = static_cast<std::uint8_t>(((mode & 0x03) << 2) | 1U);
        unsigned sum = 0;
        for (std::size_t idx = 3; idx + 1 < frame.size(); ++idx) {
            sum += frame[idx];
        }
        frame.back() = static_cast<std::uint8_t>(sum);
        return frame;
    };

    std::string real_driver_error;
    auto raw_transport_owned = std::make_unique<RawFrameTransport>();
    auto* raw_transport = raw_transport_owned.get();
    const plane::camera::PodMotionLimits d75_limits{-60.0, 60.0, -80.0, 30.0, 60.0, 60.0};
    auto real_driver = plane::camera::make_pod_driver("aisheng-d75", std::move(raw_transport_owned), real_driver_error,
                                                      nullptr, d75_limits);
    if (!real_driver) return 75;
    auto lazy_config = config;
    lazy_config.pod_model = "aisheng-d75";
    plane::camera::CameraControlModule lazy_camera(lazy_config, std::move(real_driver));
    if (!lazy_camera.init() || !lazy_camera.start()) return 76;

    raw_transport->push(make_aisheng_frame(/*servo=*/4, /*mode=*/3, /*tracking=*/true));

    if (!wait_for([&] {
            const auto gimbal = lazy_camera.gimbal_state();
            const auto state = lazy_camera.pod_state();
            if (!gimbal || !state || !state->connected || !lazy_camera.tracking_valid()) {
                return false;
            }
            const auto yaw_it = state->fields.find("偏航角（°）");
            const auto servo_it = state->fields.find("伺服状态");
            const auto mode_it = state->fields.find("导引头模式");
            return gimbal->yaw_deg == 7.5 && gimbal->pitch_deg == -12.0 &&
                   yaw_it != state->fields.end() && std::get<double>(yaw_it->second) == 7.5 &&
                   servo_it != state->fields.end() && std::get<std::string>(servo_it->second) == "自稳" &&
                   mode_it != state->fields.end() && std::get<std::string>(mode_it->second) == "自动锁定" &&
                   state->fields.count("目标类型") == 0;
        })) {
        return 77;
    }
    lazy_camera.stop();
    if (const auto stopped_state = lazy_camera.pod_state();
        !stopped_state || stopped_state->connected || !stopped_state->fields.empty()) {
        return 78;
    }

    // D75 回归 1：电锁态任务 AutoLockTarget 排队 0x5F 期间被任务取消（set_task_auto_lock_enabled(false)），
    // 新代次 UnlockTarget 必须立即放行并清除待发 0x5F，不得发送 0x5F。
    {
        auto transport_owned = std::make_unique<RawFrameTransport>();
        auto* transport = transport_owned.get();
        auto driver = plane::camera::make_pod_driver("aisheng-d75", std::move(transport_owned), real_driver_error,
                                                     nullptr, d75_limits);
        if (!driver) return 79;
        plane::camera::CameraControlModule d75_cam(lazy_config, std::move(driver));
        if (!d75_cam.init() || !d75_cam.start()) return 80;
        transport->push(make_aisheng_frame(/*servo=*/1, /*mode=*/0, /*tracking=*/false));
        if (!wait_for([&] { return d75_cam.pod_state()->connected; })) return 81;

        d75_cam.set_task_auto_lock_enabled(true);
        if (!wait_for([&] {
                const auto cmds = transport->sent_commands_snapshot();
                return !cmds.empty() && cmds.front() == 0x3F;
            })) {
            return 82;
        }
        // 在 0x5F 仍在电锁队列中尚未发出时立即退出自动锁定
        d75_cam.set_task_auto_lock_enabled(false);
        // 推送就绪态遥测确认 0x5F 已被取消，最终仅发出 0xF5 和 0x8E
        std::this_thread::sleep_for(60ms);
        transport->push(make_aisheng_frame(/*servo=*/4, /*mode=*/0, /*tracking=*/false));
        if (!wait_for([&] {
                const auto cmds = transport->sent_commands_snapshot();
                return std::find(cmds.begin(), cmds.end(), 0xF5) != cmds.end() &&
                       std::find(cmds.begin(), cmds.end(), 0x8E) != cmds.end();
            })) {
            return 83;
        }
        const auto cmds = transport->sent_commands_snapshot();
        if (std::find(cmds.begin(), cmds.end(), 0x5F) != cmds.end()) {
            return 84;
        }
        d75_cam.stop();
    }

    // D75 回归 2：电锁态残留普通人工 SetAngles（无 task_auto_lock）时 stop() 不应等待 600 ms 或继续发 0x9E。
    {
        auto transport_owned = std::make_unique<RawFrameTransport>();
        auto* transport = transport_owned.get();
        auto driver = plane::camera::make_pod_driver("aisheng-d75", std::move(transport_owned), real_driver_error,
                                                     nullptr, d75_limits);
        if (!driver) return 85;
        plane::camera::CameraControlModule d75_cam(lazy_config, std::move(driver));
        if (!d75_cam.init() || !d75_cam.start()) return 86;
        transport->push(make_aisheng_frame(/*servo=*/1, /*mode=*/0, /*tracking=*/false));
        if (!wait_for([&] { return d75_cam.pod_state()->connected; })) return 87;

        plane::common::PodCommand manual_angles;
        manual_angles.type = plane::common::PodCommandType::SetAngles;
        manual_angles.yaw_deg = 10.0;
        manual_angles.pitch_deg = -5.0;
        d75_cam.submit_command(manual_angles, Clock::now());
        if (!wait_for([&] {
                const auto cmds = transport->sent_commands_snapshot();
                return !cmds.empty() && cmds.front() == 0x9E;
            })) {
            return 88;
        }
        const auto unlock_before_stop = transport->sent_commands_snapshot().size();
        const auto stop_begin = Clock::now();
        d75_cam.stop();
        const auto stop_elapsed = Clock::now() - stop_begin;
        if (stop_elapsed >= 300ms || transport->sent_commands_snapshot().size() != unlock_before_stop) {
            return 89;
        }
    }
    // D75 回归 3：两轴型号未提供导引头参数文件时，CameraControlModule 降级报告控制提示且不阻塞初始化。
    {
        auto missing_seeker_config = config;
        missing_seeker_config.pod_model = "aisheng-d75";
        missing_seeker_config.pod_local_ip = "127.0.0.1";
        missing_seeker_config.pod_control_url = "tcp://127.0.0.1:8001";
        missing_seeker_config.seeker_config_file.clear();
        plane::camera::CameraControlModule degraded_camera(missing_seeker_config);
        if (!degraded_camera.init()) return 90;
        const auto degraded_state = degraded_camera.pod_state();
        if (!degraded_state || degraded_state->connected ||
            degraded_state->seekerType != plane::common::SeekerType::TwoAxisGimbal) {
            return 91;
        }
        const auto hint = degraded_state->fields.find("控制提示");
        if (hint == degraded_state->fields.end() ||
            std::get<std::string>(hint->second).find("缺少两轴导引头参数文件路径") == std::string::npos) {
            return 92;
        }
    }
    // D75 回归 4：建连默认长焦自动切短焦与手动长短焦切换。
    {
        auto make_aisheng_lens_frame = [&](unsigned servo, unsigned mode, bool tracking, unsigned lens) {
            auto frame = make_aisheng_frame(servo, mode, tracking);
            frame[4] = static_cast<std::uint8_t>((frame[4] & ~0x18U) | ((lens & 0x03U) << 3));
            unsigned sum = 0;
            for (std::size_t idx = 3; idx + 1 < frame.size(); ++idx) {
                sum += frame[idx];
            }
            frame.back() = static_cast<std::uint8_t>(sum);
            return frame;
        };

        auto transport_owned = std::make_unique<RawFrameTransport>();
        auto* transport = transport_owned.get();
        auto driver = plane::camera::make_pod_driver("aisheng-d75", std::move(transport_owned), real_driver_error,
                                                     nullptr, d75_limits);
        if (!driver) return 97;
        plane::camera::CameraControlModule lens_cam(lazy_config, std::move(driver));
        if (!lens_cam.init() || !lens_cam.start()) return 98;

        // 建连首帧电锁 + 长焦 -> 自动发 0x53（不发 0x9E）
        transport->push(make_aisheng_lens_frame(/*servo=*/1, /*mode=*/0, /*tracking=*/false, /*lens=*/2));
        if (!wait_for([&] {
                const auto cmds = transport->sent_commands_snapshot();
                return cmds.size() == 1 && cmds.front() == 0x53;
            })) {
            return 99;
        }
        // 遥测确认广角后，手动提交 SwitchToTeleLens 发出 0x53
        std::this_thread::sleep_for(60ms);
        transport->push(make_aisheng_lens_frame(/*servo=*/1, /*mode=*/0, /*tracking=*/false, /*lens=*/1));
        if (!wait_for([&] {
                const auto state = lens_cam.pod_state();
                if (!state || !state->connected) return false;
                const auto it = state->fields.find("活动镜头");
                return it != state->fields.end() && std::get<std::string>(it->second) == "广角";
            })) {
            return 100;
        }
        lens_cam.submit_command(plane::common::PodCommand{plane::common::PodCommandType::SwitchToTeleLens},
                                Clock::now());
        if (!wait_for([&] {
                const auto cmds = transport->sent_commands_snapshot();
                return cmds.size() == 2 && cmds.back() == 0x53;
            })) {
            return 101;
        }
        lens_cam.stop();
    }

    // 捷联回归：真实 JielianA2416aDriver 任务自动锁定确认、短暂丢失抖动零重发、1000 ms 持续失锁单帧 0x5F 保活、
    // 自主识别掉零恢复及链路闪断重连保护。
    {
        auto make_jielian_frame = [](bool autonomous_detection, bool tracking) {
            plane::camera::PodFrame frame(104, 0);
            frame[0] = 0x55;
            frame[1] = 0xAA;
            frame[2] = 0x68;
            frame[3] = 1;
            frame[4] = static_cast<std::uint8_t>(0x48U | (tracking ? 0x01U : 0x00U));
            frame[27] = autonomous_detection ? 1 : 0;
            frame[76] = 0;
            unsigned sum = 0;
            for (std::size_t idx = 3; idx + 1 < frame.size(); ++idx) {
                sum += frame[idx];
            }
            frame.back() = static_cast<std::uint8_t>(sum);
            return frame;
        };

        auto jielian_config = config;
        jielian_config.pod_model = "jielian_a2416a";
        auto transport_owned = std::make_unique<RawFrameTransport>();
        auto* transport = transport_owned.get();
        auto driver = plane::camera::make_pod_driver("jielian_a2416a", std::move(transport_owned), real_driver_error);
        if (!driver) return 102;
        plane::camera::CameraControlModule jl_cam(jielian_config, std::move(driver));
        if (!jl_cam.init() || !jl_cam.start()) return 103;

        // 1. 初始 det_en=0, trk=0 -> 开启任务自动锁定发出 0x3F + 0x5F
        transport->push(make_jielian_frame(/*autonomous_detection=*/false, /*tracking=*/false));
        if (!wait_for([&] { return jl_cam.pod_state()->connected; })) return 104;

        jl_cam.set_task_auto_lock_enabled(true);
        if (!wait_for([&] {
                const auto cmds = transport->sent_commands_snapshot();
                return cmds.size() >= 2 && cmds[0] == 0x3F && cmds[1] == 0x5F;
            })) {
            return 105;
        }
        // 回报 det_en=1, trk=0 即可确认，400 ms 短窗内不得重复发 0x3F 或 0x5F
        std::this_thread::sleep_for(40ms);
        transport->push(make_jielian_frame(/*autonomous_detection=*/true, /*tracking=*/false));
        const auto after_init_count = transport->sent_commands_snapshot().size();
        for (int i = 0; i < 3; ++i) {
            std::this_thread::sleep_for(150ms);
            transport->push(make_jielian_frame(/*autonomous_detection=*/true, /*tracking=*/false));
        }
        if (transport->sent_commands_snapshot().size() != after_init_count) {
            return 106;
        }

        // 2. 进入锁定后模拟短暂丢失抖动（1 -> 0 持续 450 ms -> 1），全程零重发
        transport->push(make_jielian_frame(/*autonomous_detection=*/true, /*tracking=*/true));
        if (!wait_for([&] { return jl_cam.tracking_valid(); })) return 107;
        const auto before_jitter_count = transport->sent_commands_snapshot().size();
        transport->push(make_jielian_frame(/*autonomous_detection=*/true, /*tracking=*/false));
        if (!wait_for([&] { return !jl_cam.tracking_valid(); })) return 108;
        for (int i = 0; i < 2; ++i) {
            std::this_thread::sleep_for(200ms);
            transport->push(make_jielian_frame(/*autonomous_detection=*/true, /*tracking=*/false));
        }
        transport->push(make_jielian_frame(/*autonomous_detection=*/true, /*tracking=*/true));
        if (!wait_for([&] { return jl_cam.tracking_valid(); })) return 109;
        if (transport->sent_commands_snapshot().size() != before_jitter_count) {
            return 110;
        }

        // 3. 持续未跟踪满 1000 ms（det_en=1）仅补发 1 帧 0x5F，绝不发 0x3F
        transport->push(make_jielian_frame(/*autonomous_detection=*/true, /*tracking=*/false));
        if (!wait_for([&] { return !jl_cam.tracking_valid(); })) return 111;
        const auto before_reassert = transport->sent_commands_snapshot().size();
        for (int i = 0; i < 7; ++i) {
            std::this_thread::sleep_for(180ms);
            transport->push(make_jielian_frame(/*autonomous_detection=*/true, /*tracking=*/false));
            if (transport->sent_commands_snapshot().size() > before_reassert) {
                break;
            }
        }
        {
            const auto cmds = transport->sent_commands_snapshot();
            if (cmds.size() != before_reassert + 1 || cmds.back() != 0x5F) {
                return 112;
            }
        }
        // 恢复锁定后，即使持续超过 1100 ms 也绝不再补发
        transport->push(make_jielian_frame(/*autonomous_detection=*/true, /*tracking=*/true));
        if (!wait_for([&] { return jl_cam.tracking_valid(); })) return 113;
        const auto locked_count = transport->sent_commands_snapshot().size();
        for (int i = 0; i < 4; ++i) {
            std::this_thread::sleep_for(300ms);
            transport->push(make_jielian_frame(/*autonomous_detection=*/true, /*tracking=*/true));
        }
        if (transport->sent_commands_snapshot().size() != locked_count) {
            return 114;
        }

        // 4. 模拟链路超时重连（>1 s 无遥测）且导引头未重启仍在跟踪（det_en=1, trk=1）-> 不补发打断
        std::this_thread::sleep_for(1100ms);
        if (!wait_for([&] { return !jl_cam.pod_state()->connected; })) return 115;
        transport->push(make_jielian_frame(/*autonomous_detection=*/true, /*tracking=*/true));
        if (!wait_for([&] { return jl_cam.pod_state()->connected && jl_cam.tracking_valid(); })) return 116;
        std::this_thread::sleep_for(120ms);
        if (transport->sent_commands_snapshot().size() != locked_count) {
            return 117;
        }

        // 5. 导引头自主识别掉零（det_en=0）-> 立即失效并重新下发完整 0x3F -> 0x5F
        const auto before_reset_count = transport->sent_commands_snapshot().size();
        transport->push(make_jielian_frame(/*autonomous_detection=*/false, /*tracking=*/false));
        if (!wait_for([&] {
                const auto cmds = transport->sent_commands_snapshot();
                return cmds.size() >= before_reset_count + 2 && cmds[before_reset_count] == 0x3F &&
                       cmds[before_reset_count + 1] == 0x5F;
            })) {
            return 118;
        }
        transport->push(make_jielian_frame(/*autonomous_detection=*/true, /*tracking=*/false));
        std::this_thread::sleep_for(60ms);

        // 6. 取消任务自动锁定 -> 依次下发 0xF5 和 0x8E
        const auto before_unlock_count = transport->sent_commands_snapshot().size();
        jl_cam.set_task_auto_lock_enabled(false);
        if (!wait_for([&] {
                const auto cmds = transport->sent_commands_snapshot();
                return cmds.size() >= before_unlock_count + 2 && cmds[before_unlock_count] == 0xF5 &&
                       cmds[before_unlock_count + 1] == 0x8E;
            })) {
            return 119;
        }
        jl_cam.stop();
    }
    return 0;
}

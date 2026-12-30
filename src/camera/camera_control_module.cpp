#include "camera/camera_control_module.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <utility>

#include "camera/pod_driver.h"
#include "camera/pod_frame_forwarder.h"
#include "core/log_value.h"
#include "core/time_utils.h"

namespace plane::camera {
namespace {

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

constexpr auto kWorkerPeriod = 20ms;
constexpr auto kRatePeriod = 100ms;
constexpr auto kRateTimeout = 500ms;
constexpr auto kLinkTimeout = 1s;
constexpr auto kOpenRetryPeriod = 1s;
constexpr auto kTaskAutoLockRetryPeriod = 250ms;
constexpr auto kTaskAutoLockWarnDelay = 1s;
constexpr auto kTaskAutoLockWarnPeriod = 1s;
// 捷联已确认开启自动锁定后，持续未跟踪满该时长才补发单帧 0x5F 保活（跨过短暂丢失抖动，且不发 0x3F）。
constexpr auto kJielianAutoLockReassertInterval = 1000ms;
constexpr std::size_t kCommandQueueLimit = 32;

bool is_rate(const common::PodCommand& command) { return command.type == common::PodCommandType::SetRate; }

bool is_stop(const common::PodCommand& command) {
    return is_rate(command) && command.pitchRate_deg_s == 0.0 && command.yawRate_deg_s == 0.0;
}

bool is_motion_command(const common::PodCommand& command) {
    return command.type == common::PodCommandType::SetRate || command.type == common::PodCommandType::ZeroPitch ||
           command.type == common::PodCommandType::ZeroYaw || command.type == common::PodCommandType::SetAngles;
}

bool is_detection_command(const common::PodCommand& command) {
    return command.type == common::PodCommandType::EnableDetection ||
           command.type == common::PodCommandType::DisableDetection;
}

bool stops_active_rate_before_apply(const common::PodCommand& command) {
    return command.type == common::PodCommandType::LockClickTarget ||
           command.type == common::PodCommandType::AutoLockTarget ||
           command.type == common::PodCommandType::UnlockTarget ||
           command.type == common::PodCommandType::EnableElectricLock ||
           command.type == common::PodCommandType::DisableElectricLock ||
           command.type == common::PodCommandType::SwitchToWideLens ||
           command.type == common::PodCommandType::SwitchToTeleLens;
}

bool cancels_task_auto_lock(const common::PodCommand& command) {
    return is_motion_command(command) || command.type == common::PodCommandType::LockClickTarget ||
           command.type == common::PodCommandType::UnlockTarget ||
           command.type == common::PodCommandType::DisableDetection ||
           command.type == common::PodCommandType::EnableElectricLock ||
           command.type == common::PodCommandType::SwitchToWideLens ||
           command.type == common::PodCommandType::SwitchToTeleLens;
}

struct AutoLockFeedback {
    std::optional<bool> enabled;
    std::optional<bool> autonomous_detection;
    bool tracking = false;
};

bool is_aisheng_gimbal_model(std::string_view pod_model) {
    return pod_model == common::kSeekerModelAishengD75 || pod_model == common::kSeekerModelAishengD65;
}

bool task_auto_lock_confirmed(const std::string& pod_model, bool desired, const AutoLockFeedback& feedback) {
    if (desired) {
        if (is_aisheng_gimbal_model(pod_model)) {
            return feedback.enabled.value_or(false);
        }
        if (pod_model == common::kSeekerModelJielianA2416a) {
            return feedback.autonomous_detection.has_value() ? *feedback.autonomous_detection : feedback.tracking;
        }
        if (pod_model == common::kSeekerModelZhongkeD80) {
            return feedback.tracking;
        }
        return false;
    }
    if (is_aisheng_gimbal_model(pod_model)) {
        return feedback.enabled.has_value() && !*feedback.enabled;
    }
    return (pod_model == common::kSeekerModelJielianA2416a || pod_model == common::kSeekerModelZhongkeD80) &&
           !feedback.tracking;
}

void log_discrete_command(const std::string& pod_model, const common::PodCommand& command) {
    switch (command.type) {
        case common::PodCommandType::LockClickTarget:
            SPDLOG_INFO("吊舱点选锁定目标: pod_model={} targetX={:.4f} targetY={:.4f}", pod_model, command.targetX,
                        command.targetY);
            break;
        case common::PodCommandType::AutoLockTarget:
            SPDLOG_INFO("吊舱自动锁定目标: pod_model={}", pod_model);
            break;
        case common::PodCommandType::UnlockTarget:
            SPDLOG_INFO("吊舱取消目标锁定: pod_model={}", pod_model);
            break;
        case common::PodCommandType::EnableDetection:
            SPDLOG_INFO("吊舱开启目标检测: pod_model={}", pod_model);
            break;
        case common::PodCommandType::DisableDetection:
            SPDLOG_INFO("吊舱关闭目标检测: pod_model={}", pod_model);
            break;
        case common::PodCommandType::EnableElectricLock:
            SPDLOG_INFO("吊舱打开电锁: pod_model={}", pod_model);
            break;
        case common::PodCommandType::DisableElectricLock:
            SPDLOG_INFO("吊舱关闭电锁: pod_model={}", pod_model);
            break;
        case common::PodCommandType::SwitchToWideLens:
            SPDLOG_INFO("吊舱切换短焦（广角）镜头: pod_model={}", pod_model);
            break;
        case common::PodCommandType::SwitchToTeleLens:
            SPDLOG_INFO("吊舱切换长焦镜头: pod_model={}", pod_model);
            break;
        default:
            break;
    }
}

}  // namespace

CameraControlModule::CameraControlModule(const core::AppConfig& config) : CameraControlModule(config, nullptr) {}

CameraControlModule::CameraControlModule(const core::AppConfig& config, std::unique_ptr<PodDriver> driver)
    : config_(config), driver_(std::move(driver)) {}

CameraControlModule::~CameraControlModule() { stop(); }

std::string CameraControlModule::name() const { return "相机控制"; }

bool CameraControlModule::init() {
    if (config_.pod_model.empty() && !driver_) {
        return true;
    }
    std::string error;
    if (!driver_) {
        std::unique_ptr<PodFrameForwarder> forwarder;
        if (config_.pod_status_forward_enabled) {
            std::string forward_error;
            forwarder = make_pod_frame_forwarder(config_.pod_status_forward_url, forward_error);
            if (!forwarder) {
                SPDLOG_WARN("导引头状态报文转发配置无法使用: pod_status_forward_url={}，{}",
                            config_.pod_status_forward_url,
                            forward_error.empty() ? std::string("初始化失败") : forward_error);
            }
        }
        std::optional<PodMotionLimits> motion_limits;
        bool limits_ready = true;
        if (plane::core::seeker_type_for_pod_model(config_.pod_model) == common::SeekerType::TwoAxisGimbal) {
            if (config_.seeker_config_file.empty()) {
                error = "缺少两轴导引头参数文件路径";
                limits_ready = false;
            } else {
                PodMotionLimits parsed_limits;
                if (!load_pod_motion_limits_from_ini(config_.seeker_config_file, parsed_limits, error)) {
                    limits_ready = false;
                } else {
                    motion_limits = parsed_limits;
                    SPDLOG_INFO(
                        "吊舱驱动已加载导引头机械限位: pod_model={} seeker_config_file={} az_min_deg={:.2f} "
                        "az_max_deg={:.2f} el_min_deg={:.2f} el_max_deg={:.2f} az_rate_max_deg_s={:.2f} "
                        "el_rate_max_deg_s={:.2f}",
                        config_.pod_model, config_.seeker_config_file,
                        core::normalize_log_zero(parsed_limits.min_yaw_deg, 2),
                        core::normalize_log_zero(parsed_limits.max_yaw_deg, 2),
                        core::normalize_log_zero(parsed_limits.min_pitch_deg, 2),
                        core::normalize_log_zero(parsed_limits.max_pitch_deg, 2),
                        core::normalize_log_zero(parsed_limits.max_yaw_rate_deg_s, 2),
                        core::normalize_log_zero(parsed_limits.max_pitch_rate_deg_s, 2));
                }
            }
        }
        if (limits_ready) {
            auto transport = make_pod_transport(config_.pod_control_url, config_.pod_local_ip, error);
            if (transport) {
                driver_ = make_pod_driver(config_.pod_model, std::move(transport), error, std::move(forwarder),
                                          motion_limits);
            }
        }
    }
    ensure_state_initialized();
    if (!driver_) {
        set_control_error("吊舱控制无法使用：" + (error.empty() ? std::string("初始化失败") : std::move(error)));
    }
    return true;
}

void CameraControlModule::ensure_state_initialized() {
    std::unique_lock<std::shared_mutex> lock(state_mutex_);
    if (!state_) {
        state_.emplace();
        state_->planeId = config_.plane_id;
        state_->model = config_.pod_model;
        state_->seekerType =
            driver_ ? driver_->seeker_type() : plane::core::seeker_type_for_pod_model(config_.pod_model);
    }
}

bool CameraControlModule::start() {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    if (!driver_) {
        return true;
    }
    ensure_state_initialized();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (running_) {
            return true;
        }
        rx_ready_ = false;
        running_ = true;
    }
    driver_->set_rx_notify([this]() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            rx_ready_ = true;
        }
        wake_.notify_one();
    });
    try {
        worker_ = std::thread(&CameraControlModule::worker_loop, this);
    } catch (...) {
        driver_->set_rx_notify({});
        std::lock_guard<std::mutex> lock(mutex_);
        running_ = false;
        throw;
    }
    return true;
}

void CameraControlModule::stop() {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    std::thread worker;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        running_ = false;
        rx_ready_ = false;
        commands_.clear();
        task_gimbal_active_ = false;
        task_gimbal_manual_override_ = false;
        ++task_gimbal_generation_;
        worker = std::move(worker_);
    }
    wake_.notify_one();
    if (worker.joinable()) {
        worker.join();
    }
    if (driver_) {
        driver_->stop();
        driver_->set_rx_notify({});
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        task_auto_lock_desired_.reset();
        ++task_auto_lock_generation_;
    }
    std::unique_lock<std::shared_mutex> state_lock(state_mutex_);
    gimbal_state_.reset();
    optical_state_.connected = false;
    optical_state_.tracking_valid = false;
    optical_state_.yaw_misalignment_deg = 0.0;
    optical_state_.pitch_misalignment_deg = 0.0;
    optical_state_.gimbal.reset();
    tracking_valid_ = false;
    latest_raw_frame_.clear();
    fields_decoder_ = nullptr;
    if (state_) {
        state_->connected = false;
        state_->fields.clear();
    }
}

void CameraControlModule::release() {}

void CameraControlModule::submit_command(const common::PodCommand& command, Clock::time_point received_at) {
    bool took_over_task_gimbal = false;
    bool submitted = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (running_) {
            if (is_motion_command(command) && task_gimbal_active_ && !task_gimbal_manual_override_) {
                task_gimbal_manual_override_ = true;
                ++task_gimbal_generation_;
                commands_.erase(std::remove_if(commands_.begin(), commands_.end(),
                                               [](const auto& value) { return value.task_gimbal; }),
                                commands_.end());
                took_over_task_gimbal = true;
            }
            if (!commands_.empty() && !commands_.back().task_gimbal && is_rate(command) &&
                is_rate(commands_.back().command)) {
                commands_.back() = {command, received_at, false, 0};
            } else {
                if (commands_.size() == kCommandQueueLimit) {
                    commands_.pop_front();
                }
                commands_.push_back({command, received_at, false, 0});
            }
            wake_.notify_one();
            submitted = true;
        }
    }
    if (took_over_task_gimbal) {
        SPDLOG_INFO("人工机械指令已接管本次任务吊舱控制: pod_model={}", config_.pod_model);
    }
    if (submitted) {
        return;
    }
    if (!driver_ && config_.pod_model.empty()) {
        set_control_error("未配置吊舱");
    }
}

void CameraControlModule::begin_task_gimbal_control() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        task_gimbal_active_ = true;
        task_gimbal_manual_override_ = false;
        ++task_gimbal_generation_;
        commands_.erase(std::remove_if(commands_.begin(), commands_.end(),
                                       [](const auto& value) { return value.task_gimbal; }),
                        commands_.end());
    }
    wake_.notify_one();
}

bool CameraControlModule::set_task_gimbal_angles(std::optional<TaskGimbalAngles> angles) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!task_gimbal_active_ || task_gimbal_manual_override_) {
            return false;
        }
        commands_.erase(std::remove_if(commands_.begin(), commands_.end(),
                                       [](const auto& value) { return value.task_gimbal; }),
                        commands_.end());
        {
            std::shared_lock<std::shared_mutex> state_lock(state_mutex_);
            if (tracking_valid_) {
                return true;
            }
        }
        if (angles) {
            if (!std::isfinite(angles->yaw_deg) || !std::isfinite(angles->pitch_deg)) {
                return true;
            }
            common::PodCommand command;
            command.type = common::PodCommandType::SetAngles;
            command.yaw_deg = angles->yaw_deg;
            command.pitch_deg = angles->pitch_deg;
            if (commands_.size() < kCommandQueueLimit) {
                commands_.push_back({command, Clock::now(), true, task_gimbal_generation_});
            }
        }
    }
    wake_.notify_one();
    return true;
}

void CameraControlModule::end_task_gimbal_control() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        task_gimbal_active_ = false;
        ++task_gimbal_generation_;
        commands_.erase(std::remove_if(commands_.begin(), commands_.end(),
                                       [](const auto& value) { return value.task_gimbal; }),
                        commands_.end());
    }
    wake_.notify_one();
}

void CameraControlModule::set_task_auto_lock_enabled(bool enabled) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (enabled) {
            if (task_auto_lock_desired_ && *task_auto_lock_desired_) {
                return;
            }
            task_auto_lock_desired_ = true;
        } else {
            if (!task_auto_lock_desired_ || !*task_auto_lock_desired_) {
                return;
            }
            task_auto_lock_desired_ = false;
        }
        ++task_auto_lock_generation_;
    }
    wake_.notify_one();
}

std::optional<common::PodState> CameraControlModule::pod_state() const {
    std::optional<common::PodState> result;
    PodFrame raw_frame;
    PodFieldsDecoder decoder = nullptr;
    std::string control_error;
    {
        std::shared_lock<std::shared_mutex> lock(state_mutex_);
        result = state_;
        if (result && fields_decoder_ != nullptr && !latest_raw_frame_.empty()) {
            decoder = fields_decoder_;
            raw_frame = latest_raw_frame_;
        }
        control_error = control_error_;
    }
    if (result) {
        if (decoder != nullptr) {
            decoder(raw_frame, result->fields);
        }
        if (!control_error.empty()) {
            result->fields["控制提示"] = std::move(control_error);
        }
    }
    return result;
}

std::optional<PodGimbalState> CameraControlModule::gimbal_state() const {
    std::shared_lock<std::shared_mutex> lock(state_mutex_);
    return gimbal_state_;
}

PodOpticalState CameraControlModule::optical_state() const {
    std::shared_lock<std::shared_mutex> lock(state_mutex_);
    return optical_state_;
}

bool CameraControlModule::tracking_valid() const {
    std::shared_lock<std::shared_mutex> lock(state_mutex_);
    return tracking_valid_;
}

void CameraControlModule::set_control_error(std::string error) {
    std::unique_lock<std::shared_mutex> lock(state_mutex_);
    if (!error.empty() && error != control_error_) {
        SPDLOG_WARN("吊舱控制: pod_model={} {}", config_.pod_model, error);
    }
    control_error_ = std::move(error);
}

void CameraControlModule::worker_loop() {
    std::optional<ReceivedCommand> active_rate;
    std::optional<Clock::time_point> last_telemetry;
    Clock::time_point last_rate_sent{};
    Clock::time_point next_open{};
    Clock::time_point task_auto_lock_started{};
    Clock::time_point task_auto_lock_next_retry{};
    Clock::time_point task_auto_lock_last_warn{};
    AutoLockFeedback task_auto_lock_feedback;
    bool task_auto_lock_feedback_valid = false;
    std::uint64_t task_auto_lock_feedback_sequence = 0;
    std::uint64_t task_auto_lock_command_feedback_sequence = 0;
    std::uint64_t observed_task_auto_lock_generation = 0;
    bool task_auto_lock_command_sent = false;
    bool task_auto_lock_confirmed_state = false;
    std::optional<Clock::time_point> jielian_untracked_since;
    bool jielian_link_lost_while_confirmed = false;
    bool opened = false;
    const auto send_stop = [&](Clock::time_point now) {
        std::string error;
        if (!driver_->apply(common::PodCommand{}, now, error)) {
            set_control_error(std::move(error));
        }
        active_rate.reset();
    };
    while (true) {
        std::deque<ReceivedCommand> commands;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait_for(lock, kWorkerPeriod, [this, &observed_task_auto_lock_generation]() {
                return !running_ || !commands_.empty() || rx_ready_ ||
                       task_auto_lock_generation_ != observed_task_auto_lock_generation;
            });
            if (!running_) {
                break;
            }
            rx_ready_ = false;
            commands.swap(commands_);
        }
        auto now = Clock::now();
        if (!opened && now >= next_open) {
            std::string error;
            opened = driver_->start(error);
            if (!opened) {
                error = "吊舱控制无法使用：" + (error.empty() ? std::string("打开链路失败") : std::move(error));
            }
            set_control_error(std::move(error));
            now = Clock::now();
            next_open = now + kOpenRetryPeriod;
        }
        if (active_rate && now - active_rate->received_at >= kRateTimeout) {
            send_stop(now);
        }
        const bool had_pending_commands = opened && driver_->has_pending_commands();
        for (const auto& input : commands) {
            if (input.task_gimbal) {
                std::lock_guard<std::mutex> lock(mutex_);
                std::shared_lock<std::shared_mutex> state_lock(state_mutex_);
                if (!task_gimbal_active_ || task_gimbal_manual_override_ || tracking_valid_ ||
                    input.task_gimbal_generation != task_gimbal_generation_) {
                    continue;
                }
            }
            if (is_rate(input.command) && !is_stop(input.command) && now - input.received_at >= kRateTimeout) {
                continue;
            }
            if (!input.task_gimbal && cancels_task_auto_lock(input.command)) {
                bool canceled = false;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (task_auto_lock_desired_) {
                        task_auto_lock_desired_.reset();
                        ++task_auto_lock_generation_;
                        canceled = true;
                    }
                }
                if (canceled) {
                    SPDLOG_INFO("人工吊舱操作已取消任务自动锁定维持: pod_model={}", config_.pod_model);
                }
            }
            if (is_motion_command(input.command) && !driver_->can_move()) {
                set_control_error("该型号不支持机械转向");
                continue;
            }
            if (!opened || (!last_telemetry && !is_stop(input.command))) {
                set_control_error("吊舱遥测未就绪");
                continue;
            }
            if (is_stop(input.command)) {
                active_rate.reset();
            }
            // 点选、取消和电锁命令一旦进入执行阶段就终止旧速度流。即使设备发送过程中失败，也不得恢复
            // 先前的速度重发，以免部分生效的锁定或电锁动作被覆盖。
            if (stops_active_rate_before_apply(input.command)) {
                active_rate.reset();
            }
            std::string error;
            const bool applied = input.task_gimbal
                                     ? driver_->apply_task_angles(input.command.yaw_deg, input.command.pitch_deg, now,
                                                                  error)
                                     : driver_->apply(input.command, now, error);
            if (!applied) {
                set_control_error(std::move(error));
                continue;
            }
            set_control_error({});
            log_discrete_command(config_.pod_model, input.command);
            if (!is_detection_command(input.command)) {
                active_rate.reset();
                if (is_rate(input.command) && !is_stop(input.command)) {
                    active_rate = input;
                    last_rate_sent = now;
                }
            }
        }
        if (active_rate && now - last_rate_sent >= kRatePeriod) {
            std::string error;
            if (!driver_->apply(active_rate->command, now, error)) {
                send_stop(now);
                set_control_error(std::move(error));
            }
            last_rate_sent = now;
        }
        if (opened) {
            now = Clock::now();
            if (auto telemetry = driver_->tick(now, /*include_fields=*/false)) {
                if (!last_telemetry) {
                    SPDLOG_INFO("收到有效吊舱遥测: pod_model={}", config_.pod_model);
                }
                last_telemetry = now;
                task_auto_lock_feedback = AutoLockFeedback{telemetry->auto_lock_enabled,
                                                           telemetry->autonomous_detection_enabled,
                                                           telemetry->tracking_valid};
                task_auto_lock_feedback_valid = true;
                ++task_auto_lock_feedback_sequence;
                const bool tracking_valid = telemetry->tracking_valid;
                {
                    std::unique_lock<std::shared_mutex> state_lock(state_mutex_);
                    state_->connected = true;
                    state_->timestamp_ms = core::now_ms();
                    tracking_valid_ = tracking_valid;
                    if (telemetry->gimbal) {
                        gimbal_state_ = PodGimbalState{telemetry->gimbal->yaw_deg,
                                                       telemetry->gimbal->pitch_deg,
                                                       telemetry->gimbal->yaw_rate_deg_s,
                                                       telemetry->gimbal->pitch_rate_deg_s,
                                                       state_->timestamp_ms,
                                                       telemetry->gimbal->los_yaw_rate_deg_s,
                                                       telemetry->gimbal->los_pitch_rate_deg_s};
                    } else {
                        gimbal_state_.reset();
                    }
                    optical_state_.connected = true;
                    optical_state_.tracking_valid = tracking_valid;
                    optical_state_.yaw_misalignment_deg = telemetry->yaw_misalignment_deg;
                    optical_state_.pitch_misalignment_deg = telemetry->pitch_misalignment_deg;
                    optical_state_.gimbal = gimbal_state_;
                    optical_state_.sample_monotonic_s =
                        std::chrono::duration<double>(now.time_since_epoch()).count();
                    ++optical_state_.frame_sequence;
                    if (telemetry->fields_decoder != nullptr && !telemetry->raw_frame.empty()) {
                        fields_decoder_ = telemetry->fields_decoder;
                        latest_raw_frame_.assign(telemetry->raw_frame.begin(), telemetry->raw_frame.end());
                        state_->fields.clear();
                    } else {
                        fields_decoder_ = nullptr;
                        latest_raw_frame_.clear();
                        state_->fields = std::move(telemetry->fields);
                    }
                }
                if (tracking_valid) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    commands_.erase(std::remove_if(commands_.begin(), commands_.end(),
                                                   [](const auto& value) { return value.task_gimbal; }),
                                    commands_.end());
                }
            }
            if (auto deferred_error = driver_->consume_deferred_error(); !deferred_error.empty()) {
                set_control_error(std::move(deferred_error));
            }
        }
        if (last_telemetry && now - *last_telemetry >= kLinkTimeout) {
            if (active_rate) {
                send_stop(now);
            }
            if (config_.pod_model == common::kSeekerModelJielianA2416a && task_auto_lock_confirmed_state) {
                jielian_link_lost_while_confirmed = true;
            }
            jielian_untracked_since.reset();
            last_telemetry.reset();
            task_auto_lock_feedback_valid = false;
            {
                std::unique_lock<std::shared_mutex> state_lock(state_mutex_);
                state_->connected = false;
                state_->fields.clear();
                latest_raw_frame_.clear();
                fields_decoder_ = nullptr;
                gimbal_state_.reset();
                optical_state_.connected = false;
                optical_state_.tracking_valid = false;
                optical_state_.yaw_misalignment_deg = 0.0;
                optical_state_.pitch_misalignment_deg = 0.0;
                optical_state_.gimbal.reset();
                tracking_valid_ = false;
            }
            SPDLOG_WARN("吊舱遥测超时: pod_model={}", config_.pod_model);
        }
        const bool has_pending_commands = opened && driver_->has_pending_commands();
        const bool completed_pending_tx =
            opened && driver_->consume_pending_tx_completed() && had_pending_commands && !has_pending_commands;

        std::optional<bool> task_auto_lock_desired;
        std::uint64_t task_auto_lock_generation = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            task_auto_lock_desired = task_auto_lock_desired_;
            task_auto_lock_generation = task_auto_lock_generation_;
        }
        if (task_auto_lock_generation != observed_task_auto_lock_generation) {
            observed_task_auto_lock_generation = task_auto_lock_generation;
            task_auto_lock_started = now;
            task_auto_lock_next_retry = Clock::time_point::min();
            task_auto_lock_last_warn = Clock::time_point::min();
            task_auto_lock_command_sent = false;
            task_auto_lock_command_feedback_sequence = task_auto_lock_feedback_sequence;
            task_auto_lock_confirmed_state = false;
            jielian_untracked_since.reset();
            jielian_link_lost_while_confirmed = false;
        }
        if (!task_auto_lock_desired) {
            continue;
        }

        const bool is_jielian_enable =
            config_.pod_model == common::kSeekerModelJielianA2416a && *task_auto_lock_desired;
        if (is_jielian_enable && jielian_link_lost_while_confirmed && task_auto_lock_feedback_valid) {
            jielian_link_lost_while_confirmed = false;
            // 仅 TCP 短暂闪断且导引头未重启、仍在有效跟踪时，直接复用确认，避免补发 0x5F 打跳当前波门。
            if (task_auto_lock_feedback.autonomous_detection.value_or(false) && task_auto_lock_feedback.tracking) {
                task_auto_lock_confirmed_state = true;
                task_auto_lock_command_sent = true;
                task_auto_lock_command_feedback_sequence =
                    task_auto_lock_feedback_sequence > 0 ? task_auto_lock_feedback_sequence - 1 : 0;
                jielian_untracked_since.reset();
                SPDLOG_INFO("捷联链路恢复后仍在有效跟踪，保持自动锁定状态不重发: pod_model={}", config_.pod_model);
            }
        }

        if (completed_pending_tx && task_auto_lock_command_sent && !task_auto_lock_confirmed_state) {
            task_auto_lock_command_feedback_sequence = task_auto_lock_feedback_sequence;
            if (now >= task_auto_lock_next_retry) {
                task_auto_lock_next_retry = now + kTaskAutoLockRetryPeriod;
            }
        }
        const bool feedback_matches = task_auto_lock_command_sent && task_auto_lock_feedback_valid &&
                                      task_auto_lock_feedback_sequence > task_auto_lock_command_feedback_sequence &&
                                      task_auto_lock_confirmed(config_.pod_model, *task_auto_lock_desired,
                                                               task_auto_lock_feedback);
        const bool confirmed =
            task_auto_lock_confirmed_state ? feedback_matches : (feedback_matches && !has_pending_commands);
        if (confirmed && !task_auto_lock_confirmed_state) {
            task_auto_lock_confirmed_state = true;
            jielian_untracked_since.reset();
            SPDLOG_INFO("任务吊舱自动锁定状态已确认: pod_model={} enabled={}", config_.pod_model,
                        *task_auto_lock_desired);
            if (!*task_auto_lock_desired) {
                std::lock_guard<std::mutex> lock(mutex_);
                if (task_auto_lock_generation_ == task_auto_lock_generation && task_auto_lock_desired_ &&
                    !*task_auto_lock_desired_) {
                    task_auto_lock_desired_.reset();
                    ++task_auto_lock_generation_;
                }
                continue;
            }
        } else if (!confirmed && task_auto_lock_confirmed_state) {
            task_auto_lock_confirmed_state = false;
            task_auto_lock_command_sent = false;
            task_auto_lock_command_feedback_sequence = task_auto_lock_feedback_sequence;
            task_auto_lock_started = now;
            task_auto_lock_next_retry = Clock::time_point::min();
            task_auto_lock_last_warn = Clock::time_point::min();
            jielian_untracked_since.reset();
            SPDLOG_WARN("任务吊舱自动锁定状态失效，开始重新下发: pod_model={}", config_.pod_model);
        }

        if (is_jielian_enable && task_auto_lock_confirmed_state && task_auto_lock_feedback_valid &&
            task_auto_lock_feedback.autonomous_detection.value_or(false)) {
            if (task_auto_lock_feedback.tracking) {
                jielian_untracked_since.reset();
            } else if (!jielian_untracked_since) {
                jielian_untracked_since = now;
            } else if (!has_pending_commands && opened && last_telemetry &&
                       now - *jielian_untracked_since >= kJielianAutoLockReassertInterval) {
                common::PodCommand command;
                command.type = common::PodCommandType::AutoLockTarget;
                std::string error;
                if (driver_->apply(command, now, error)) {
                    const auto untracked_ms =
                        std::chrono::duration_cast<std::chrono::milliseconds>(now - *jielian_untracked_since).count();
                    SPDLOG_INFO("捷联持续未捕获目标，补发单帧自动锁定保活: pod_model={} untracked_ms={}",
                                config_.pod_model, untracked_ms);
                    set_control_error({});
                } else {
                    set_control_error(std::move(error));
                }
                jielian_untracked_since = now;
            }
        }

        const bool allow_task_auto_lock_apply = !task_auto_lock_command_sent || !has_pending_commands;
        if (!task_auto_lock_confirmed_state && opened && last_telemetry && now >= task_auto_lock_next_retry &&
            allow_task_auto_lock_apply) {
            common::PodCommand command;
            command.type = *task_auto_lock_desired ? common::PodCommandType::AutoLockTarget
                                                   : common::PodCommandType::UnlockTarget;
            std::string error;
            if (driver_->apply(command, now, error)) {
                if (!task_auto_lock_command_sent) {
                    SPDLOG_INFO("任务请求吊舱自动锁定状态: pod_model={} enabled={}", config_.pod_model,
                                *task_auto_lock_desired);
                }
                task_auto_lock_command_sent = true;
                task_auto_lock_command_feedback_sequence = task_auto_lock_feedback_sequence;
                set_control_error({});
            } else {
                set_control_error(std::move(error));
            }
            task_auto_lock_next_retry = now + kTaskAutoLockRetryPeriod;
        }
        if (!task_auto_lock_confirmed_state && now - task_auto_lock_started >= kTaskAutoLockWarnDelay &&
            (task_auto_lock_last_warn == Clock::time_point::min() ||
             now - task_auto_lock_last_warn >= kTaskAutoLockWarnPeriod)) {
            SPDLOG_WARN("任务吊舱自动锁定状态尚未确认: pod_model={} enabled={} connected={}", config_.pod_model,
                        *task_auto_lock_desired, last_telemetry.has_value());
            task_auto_lock_last_warn = now;
        }
    }
    if (opened) {
        bool should_flush = false;
        if (active_rate) {
            send_stop(Clock::now());
            should_flush = true;
        }
        bool task_auto_lock_pending = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            task_auto_lock_pending = task_auto_lock_desired_.has_value();
        }
        if (task_auto_lock_pending) {
            std::string error;
            common::PodCommand unlock;
            unlock.type = common::PodCommandType::UnlockTarget;
            if (driver_->apply(unlock, Clock::now(), error)) {
                SPDLOG_INFO("相机模块停止前已尽力关闭任务自动锁定: pod_model={}", config_.pod_model);
                should_flush = true;
            } else {
                SPDLOG_WARN("相机模块停止前关闭任务自动锁定失败: pod_model={} {}", config_.pod_model, error);
            }
        }
        if (should_flush) {
            const auto flush_deadline = Clock::now() + 600ms;
            while (driver_->has_pending_commands() && Clock::now() < flush_deadline) {
                std::this_thread::sleep_for(10ms);
                driver_->tick(Clock::now(), /*include_fields=*/false);
            }
        }
        driver_->stop();
    }
}

}  // namespace plane::camera

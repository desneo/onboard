#include <spdlog/spdlog.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>
#include <string>
#include <string_view>
#include <utility>

#include "camera/camera_control_module.h"
#include "communication/communication_events.h"
#include "communication/communication_module.h"
#include "core/build_info.h"
#include "core/config.h"
#include "core/deps_check.h"
#include "core/event_bus.h"
#include "core/log.h"
#include "core/log_level_watcher.h"
#include "core/log_pattern.h"
#include "core/runtime.h"
#include "core/system_param_store.h"
#include "flight_control/flight_control_events.h"
#include "flight_control/flight_control_module.h"
#include "plugin/plugin_management.h"
#include "state/state_monitor.h"
#include "state/state_store.h"
#include "target/target_store.h"
#include "task/task_execution_engine.h"
#include "task/task_scheduler.h"

namespace {

volatile std::sig_atomic_t g_stop_requested = 0;

void handle_stop_signal(int) { g_stop_requested = 1; }

void install_signal_handlers() {
    std::signal(SIGPIPE, SIG_IGN);
    struct sigaction action {};
    action.sa_handler = handle_stop_signal;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);
}

bool init_logging_safe(const plane::core::LogOptions& options) {
    try {
        plane::core::init_logging(options);
        return true;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "初始化日志系统失败: log_dir=%s 原因=%s\n", options.log_dir.c_str(), error.what());
        return false;
    }
}

}  // namespace

int main(int argc, char** argv) {
    install_signal_handlers();
    const std::string config_path = "config/plane.ini";
    plane::core::set_project_log_pattern();
    plane::core::LogOptions log_options;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--deps-check") {
            return plane::core::run_deps_check();
        }
        if (arg == "--no-console") {
            log_options.console = false;
        }
    }

    plane::core::AppConfig config;
    if (!init_logging_safe(log_options)) {
        return 1;
    }

    if (!plane::core::load_config(config_path, config)) {
        plane::core::shutdown_logging();
        return 1;
    }
    const std::string log_dir = config.log_dir.empty() ? log_options.log_dir : config.log_dir;
    if (log_dir != log_options.log_dir || config.log_flush_interval_ms != log_options.flush_interval_ms ||
        config.log_level != log_options.level) {
        log_options.log_dir = log_dir;
        log_options.flush_interval_ms = config.log_flush_interval_ms;
        log_options.level = config.log_level;
        plane::core::shutdown_logging();
        if (!init_logging_safe(log_options)) {
            return 1;
        }
    }

    const plane::core::BuildInfo build_info = plane::core::current_build_info();
    SPDLOG_INFO("plane 程序启动: version={} git_hash={} build_type={}", build_info.version, build_info.git_hash,
                build_info.build_type);
    SPDLOG_INFO(
        "运行配置: safeHeight_m={:.1f} state_report_period_ms={} fc_telemetry_rate_hz={} "
        "fc_high_rate_attitude_hz={} rc_smooth_takeover_enabled={} rc_smooth_takeover_channel={} is_sim={} "
        "flush_interval_ms={} log_level={} guidance_mode={} geofence_enabled={} geofence_max_height_m={:.1f}",
        config.system_param.safeHeight_m, config.state_report_period_ms, config.fc_telemetry_rate_hz,
        config.fc_high_rate_attitude_hz, config.fc_rc_smooth_takeover_enabled ? "true" : "false",
        config.fc_rc_smooth_takeover_channel, config.is_sim ? "true" : "false", config.log_flush_interval_ms,
        plane::core::log_level_name(config.log_level),
        plane::core::anti_uav_guidance_mode_name(config.anti_uav_guidance_mode),
        config.geofence_enabled ? "true" : "false", config.geofence_max_height_m);

    plane::core::LogLevelWatcher log_level_watcher(config_path);
    log_level_watcher.start();

    plane::core::EventBus event_bus;
    event_bus.subscribe<plane::communication::CommunicationError>(
        plane::communication::events::kError,
        [](const plane::communication::CommunicationError& error) { SPDLOG_ERROR("通信错误事件: {}", error.detail); });
    auto flight_control = std::make_unique<plane::flight_control::FlightControlModule>(event_bus, config);
    auto state_store = std::make_unique<plane::state::StateStore>(event_bus, config);
    state_store->set_own_state_provider([fc = flight_control.get()]() { return fc->own_state(); });
    auto system_param_store = std::make_unique<plane::core::SystemParamStore>(event_bus, config);
    auto plugin_management = std::make_unique<plane::plugin::PluginManagement>();
    auto camera_control = std::make_unique<plane::camera::CameraControlModule>(config);
    auto target_store = std::make_unique<plane::target::TargetStore>(event_bus, config);
    auto task_engine = std::make_unique<plane::task::TaskExecutionEngine>(
        event_bus, config, *flight_control, *state_store, *system_param_store, *target_store, *camera_control);
    auto task_scheduler = std::make_unique<plane::task::TaskScheduler>(event_bus, config, task_engine.get());
    auto communication = std::make_unique<plane::communication::CommunicationModule>(
        event_bus, config, *state_store, *task_scheduler, camera_control.get(), task_engine.get());
    task_scheduler->set_communication(*communication);
    auto state_monitor = std::make_unique<plane::state::StateMonitor>(event_bus, config, *communication);

    plane::core::Runtime runtime;
    runtime.add_module(std::move(flight_control));
    runtime.add_module(std::move(state_store));
    runtime.add_module(std::move(system_param_store));
    runtime.add_module(std::move(plugin_management));
    runtime.add_module(std::move(camera_control));
    runtime.add_module(std::move(target_store));
    runtime.add_module(std::move(task_engine));
    runtime.add_module(std::move(task_scheduler));
    runtime.add_module(std::move(communication));
    runtime.add_module(std::move(state_monitor));
    if (!runtime.run()) {
        log_level_watcher.stop();
        plane::core::shutdown_logging();
        return 1;
    }

    SPDLOG_INFO("系统运行中，Ctrl+C 退出");
    while (g_stop_requested == 0 && !plane::core::fatal_requested()) {
        log_level_watcher.wait_for_change(std::chrono::milliseconds(100));
    }

    int exit_code = 0;
    if (plane::core::fatal_requested()) {
        SPDLOG_ERROR("检测到致命错误，开始关闭: {}", plane::core::fatal_reason());
        exit_code = 1;
    } else {
        SPDLOG_INFO("收到退出信号，开始关闭");
    }

    log_level_watcher.stop();
    runtime.shutdown();

    plane::core::shutdown_logging();
    return exit_code;
}

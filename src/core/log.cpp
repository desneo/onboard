#include "core/log.h"

#include <spdlog/sinks/rotating_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include <chrono>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <vector>

#include "core/log_pattern.h"

namespace plane::core {
void init_logging(const LogOptions& options) {
    if (options.flush_interval_ms <= 0) {
        throw std::invalid_argument("flush_interval_ms 必须为正整数");
    }
    // 先回收旧刷新线程并保留未写出的日志，再替换默认 logger。
    spdlog::flush_every(std::chrono::milliseconds::zero());
    if (auto logger = spdlog::default_logger()) {
        logger->flush();
    }
    std::filesystem::create_directories(options.log_dir);

    std::vector<spdlog::sink_ptr> sinks;
    if (options.console) {
        sinks.push_back(std::make_shared<spdlog::sinks::stdout_color_sink_mt>());
    }
    sinks.push_back(std::make_shared<spdlog::sinks::rotating_file_sink_mt>(
        options.log_dir + "/" + options.app_name + ".log", options.max_file_size_bytes, options.max_files));

    auto logger = std::make_shared<spdlog::logger>(options.app_name, sinks.begin(), sinks.end());
    logger->set_level(options.level);
    // 警告及错误立即刷新，普通日志由单个周期线程批量刷新。
    logger->flush_on(spdlog::level::warn);
    spdlog::set_default_logger(logger);
    set_project_log_pattern();
    spdlog::flush_every(std::chrono::milliseconds(options.flush_interval_ms));
}

bool set_log_level(spdlog::level::level_enum level) {
    const auto logger = spdlog::default_logger();
    if (!logger) {
        return false;
    }
    const auto previous = logger->level();
    if (previous == level) {
        return false;
    }

    const bool more_restrictive = static_cast<int>(level) > static_cast<int>(previous);
    const auto active_threshold = more_restrictive ? previous : level;
    const auto message_level = static_cast<int>(active_threshold) < static_cast<int>(spdlog::level::info)
                                   ? spdlog::level::info
                                   : active_threshold;
    if (more_restrictive) {
        logger->log(spdlog::source_loc{__FILE__, __LINE__, SPDLOG_FUNCTION}, message_level,
                    "日志级别已更新: 原级别={} 新级别={}", log_level_name(previous), log_level_name(level));
        logger->set_level(level);
    } else {
        logger->set_level(level);
        logger->log(spdlog::source_loc{__FILE__, __LINE__, SPDLOG_FUNCTION}, message_level,
                    "日志级别已更新: 原级别={} 新级别={}", log_level_name(previous), log_level_name(level));
    }
    return true;
}

spdlog::level::level_enum current_log_level() {
    const auto logger = spdlog::default_logger();
    return logger ? logger->level() : spdlog::level::info;
}

void shutdown_logging() {
    if (auto logger = spdlog::default_logger()) {
        logger->flush();
    }
    spdlog::shutdown();
}

}  // namespace plane::core

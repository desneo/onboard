#pragma once

#include <spdlog/common.h>

#include <cstddef>
#include <string>
#include <string_view>

namespace plane::core {

inline constexpr int kDefaultLogFlushIntervalMs = 1000;

/// 将小写配置值直接解析为 spdlog 日志级别；非法值不修改 out。
inline bool parse_log_level(std::string_view value, spdlog::level::level_enum& out) {
    if (value == "trace") {
        out = spdlog::level::trace;
    } else if (value == "debug") {
        out = spdlog::level::debug;
    } else if (value == "info") {
        out = spdlog::level::info;
    } else if (value == "warn") {
        out = spdlog::level::warn;
    } else if (value == "error") {
        out = spdlog::level::err;
    } else if (value == "critical") {
        out = spdlog::level::critical;
    } else if (value == "off") {
        out = spdlog::level::off;
    } else {
        return false;
    }
    return true;
}

/// 返回日志级别对应的小写配置值。
inline std::string_view log_level_name(spdlog::level::level_enum level) {
    switch (level) {
        case spdlog::level::trace:
            return "trace";
        case spdlog::level::debug:
            return "debug";
        case spdlog::level::info:
            return "info";
        case spdlog::level::warn:
            return "warn";
        case spdlog::level::err:
            return "error";
        case spdlog::level::critical:
            return "critical";
        case spdlog::level::off:
            return "off";
        case spdlog::level::n_levels:
            break;
    }
    return "info";
}

/// 日志配置；默认写入 logs/plane.log，单文件 50 MB、保留 plane.1.log 至 plane.5.log。
struct LogOptions {
    std::string app_name = "plane";
    std::string log_dir = "logs";
    std::size_t max_file_size_bytes = 50 * 1024 * 1024;
    std::size_t max_files = 5;
    bool console = true;
    int flush_interval_ms = kDefaultLogFlushIntervalMs;
    spdlog::level::level_enum level = spdlog::level::info;
};

/// 初始化全局日志；项目代码统一通过 spdlog 输出。
void init_logging(const LogOptions& options);

/// 原子更新全局日志级别；级别未变化或尚未初始化时返回 false。
bool set_log_level(spdlog::level::level_enum level);

/// 返回当前全局日志级别；尚未初始化时返回 Info。
spdlog::level::level_enum current_log_level();

/// 刷盘并释放全局日志。
void shutdown_logging();

}  // namespace plane::core

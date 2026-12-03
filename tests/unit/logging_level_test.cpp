#include <spdlog/spdlog.h>

#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "core/config.h"
#include "core/log.h"
#include "core/log_level_watcher.h"

namespace {

using namespace std::chrono_literals;
using SpdlogLevel = spdlog::level::level_enum;

void require(bool condition, const std::string& detail) {
    if (!condition) {
        throw std::runtime_error(detail);
    }
}

class TemporaryDirectory {
   public:
    TemporaryDirectory() {
        char pattern[] = "/tmp/plane-logging-level-XXXXXX";
        const char* created = ::mkdtemp(pattern);
        if (created == nullptr) {
            throw std::runtime_error("创建日志级别测试临时目录失败");
        }
        path = created;
    }

    ~TemporaryDirectory() { std::filesystem::remove_all(path); }

    std::filesystem::path path;
};

void write_file(const std::filesystem::path& path, std::string_view content) {
    std::ofstream file(path, std::ios::trunc);
    file << content;
    require(static_cast<bool>(file), "写入测试配置失败: " + path.string());
}

std::string read_file(const std::filesystem::path& path) {
    std::ifstream file(path);
    return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

std::size_t count_text(std::string_view text, std::string_view pattern) {
    std::size_t count = 0;
    for (auto pos = text.find(pattern); pos != std::string_view::npos;
         pos = text.find(pattern, pos + pattern.size())) {
        ++count;
    }
    return count;
}

void test_level_parse() {
    const std::vector<std::pair<std::string_view, SpdlogLevel>> cases = {
        {"trace", spdlog::level::trace}, {"debug", spdlog::level::debug},
        {"info", spdlog::level::info},   {"warn", spdlog::level::warn},
        {"error", spdlog::level::err},   {"critical", spdlog::level::critical},
        {"off", spdlog::level::off},
    };
    for (const auto& [name, expected] : cases) {
        auto actual = spdlog::level::info;
        require(plane::core::parse_log_level(name, actual) && actual == expected,
                "无法解析日志级别: " + std::string(name));
        require(plane::core::log_level_name(expected) == name, "日志级别名称未保持往返一致");
    }

    auto unchanged = spdlog::level::warn;
    for (const std::string_view invalid : {"DEBUG", "warning", "", " debug", "debug "}) {
        require(!plane::core::parse_log_level(invalid, unchanged) && unchanged == spdlog::level::warn,
                "非法日志级别不应被接受或修改输出参数: " + std::string(invalid));
    }
}

void test_level_config(const std::filesystem::path& path) {
    std::string error;
    auto level = spdlog::level::warn;

    write_file(path, "[system]\nlog_dir = logs\n[logging]\nlevel = debug\nflush_interval_ms = 1000\n");
    require(plane::core::load_log_level(path.string(), level, error) && level == spdlog::level::debug && error.empty(),
            "无法从配置读取 debug 日志级别: " + error);

    write_file(path, "[logging]\nflush_interval_ms = 1000\n");
    level = spdlog::level::warn;
    require(plane::core::load_log_level(path.string(), level, error) && level == spdlog::level::info,
            "缺少 logging.level 时应恢复默认 info");

    for (const std::string& content : {
             std::string("[logging]\nlevel = invalid\n"),
             std::string("[logging]\nlevel = debug\nlevel = info\n"),
             std::string("level = debug\n"),
         }) {
        write_file(path, content);
        level = spdlog::level::critical;
        require(!plane::core::load_log_level(path.string(), level, error) && level == spdlog::level::critical &&
                    !error.empty(),
                "非法运行时日志配置应被拒绝并保留当前级别");
    }

    const auto profile_path = path.parent_path() / "profile.ini";
    write_file(profile_path,
               "[uav1]\nboard_ip = 192.168.1.100\nfc_url = udpout://192.168.1.56:14580\n");
    write_file(path,
               "[deployment]\nprofile = " + profile_path.string() +
                   "\n[camera]\npod_state_report_hz = 5\n"
                   "[behavior_tree]\ntree_update_rate_hz = 20\n"
                   "[midcourse]\ntarget_history_size = 20\ntarget_timeout_ms = 5000\n"
                   "[logging]\nlevel = critical\n");
    const std::vector<std::string> addresses{"192.168.1.100"};
    plane::core::AppConfig config;
    require(plane::core::load_config(path.string(), config, &addresses) &&
                config.log_level == spdlog::level::critical,
            "启动配置未加载 logging.level");
    write_file(path,
               "[deployment]\nprofile = " + profile_path.string() +
                   "\n[camera]\npod_state_report_hz = 5\n"
                   "[behavior_tree]\ntree_update_rate_hz = 20\n"
                   "[midcourse]\ntarget_history_size = 20\ntarget_timeout_ms = 5000\n"
                   "[logging]\nlevel = invalid\n");
    require(!plane::core::load_config(path.string(), config, &addresses) &&
                config.log_level == spdlog::level::critical,
            "启动配置包含非法日志级别时未保留原有效配置");
}

void test_level_filter(const std::filesystem::path& directory) {
    plane::core::LogOptions options;
    options.log_dir = directory.string();
    options.console = false;
    options.flush_interval_ms = 50;
    options.level = spdlog::level::info;
    plane::core::init_logging(options);
    const auto log_path = directory / "plane.log";

    SPDLOG_DEBUG("info 阶段不可见的 debug 标记");
    SPDLOG_INFO("info 阶段可见标记");
    spdlog::default_logger()->flush();
    std::string text = read_file(log_path);
    require(text.find("info 阶段可见标记") != std::string::npos &&
                text.find("info 阶段不可见的 debug 标记") == std::string::npos,
            "info 级别过滤不正确");

    require(plane::core::set_log_level(spdlog::level::debug) &&
                plane::core::current_log_level() == spdlog::level::debug,
            "无法切换为 debug");
    SPDLOG_DEBUG("debug 阶段可见标记");
    spdlog::default_logger()->flush();
    require(read_file(log_path).find("debug 阶段可见标记") != std::string::npos, "debug 日志未在切换后输出");
    require(!plane::core::set_log_level(spdlog::level::debug), "相同级别不应重复切换");

    require(plane::core::set_log_level(spdlog::level::info), "无法恢复为 info");
    SPDLOG_DEBUG("恢复 info 后不可见的 debug 标记");
    SPDLOG_INFO("恢复 info 后可见标记");
    spdlog::default_logger()->flush();
    text = read_file(log_path);
    require(text.find("恢复 info 后可见标记") != std::string::npos &&
                text.find("恢复 info 后不可见的 debug 标记") == std::string::npos,
            "恢复 info 后仍输出 debug 日志");

    const std::vector<std::pair<SpdlogLevel, SpdlogLevel>> boundaries = {
        {spdlog::level::trace, spdlog::level::trace}, {spdlog::level::debug, spdlog::level::debug},
        {spdlog::level::info, spdlog::level::info},   {spdlog::level::warn, spdlog::level::warn},
        {spdlog::level::err, spdlog::level::err},     {spdlog::level::critical, spdlog::level::critical},
    };
    for (const auto& [level, threshold] : boundaries) {
        plane::core::set_log_level(level);
        const auto logger = spdlog::default_logger();
        require(plane::core::current_log_level() == level && logger->should_log(threshold),
                "日志级别未放行自身阈值: " + std::string(plane::core::log_level_name(level)));
        if (threshold != spdlog::level::trace) {
            const auto lower = static_cast<spdlog::level::level_enum>(static_cast<int>(threshold) - 1);
            require(!logger->should_log(lower),
                    "日志级别未过滤低于阈值的消息: " + std::string(plane::core::log_level_name(level)));
        }
    }
    require(plane::core::set_log_level(spdlog::level::off) &&
                !spdlog::default_logger()->should_log(spdlog::level::critical),
            "off 未关闭全部日志输出");
    require(plane::core::set_log_level(spdlog::level::info), "无法从 off 恢复日志输出");
    plane::core::shutdown_logging();
}

void test_watcher(const std::filesystem::path& directory) {
    const auto config_dir = directory / "config";
    const auto config_path = config_dir / "plane.ini";
    const auto temporary_path = config_dir / "plane.ini.tmp";
    std::filesystem::create_directories(config_dir);
    write_file(config_path, "[logging]\nlevel = info\n");

    plane::core::LogOptions options;
    options.log_dir = (directory / "logs").string();
    options.console = false;
    options.flush_interval_ms = 50;
    options.level = spdlog::level::info;
    plane::core::init_logging(options);
    const auto log_path = directory / "logs/plane.log";

    plane::core::LogLevelWatcher watcher(config_path.string());
    require(watcher.start() && watcher.active(), "日志级别监视器启动失败");

    write_file(config_path, "[logging]\nlevel = debug\n");
    watcher.wait_for_change(2s);
    require(plane::core::current_log_level() == spdlog::level::debug, "直接写入未触发 debug 热更新");
    spdlog::default_logger()->flush();
    const auto changes_before = count_text(read_file(log_path), "日志级别已更新");

    write_file(config_path, "[logging]\nlevel = debug\n");
    watcher.wait_for_change(2s);
    spdlog::default_logger()->flush();
    require(count_text(read_file(log_path), "日志级别已更新") == changes_before,
            "保存相同日志级别时发生重复切换");

    write_file(config_path, "[logging]\nlevel = invalid\n");
    watcher.wait_for_change(2s);
    require(plane::core::current_log_level() == spdlog::level::debug, "非法配置改变了当前日志级别");

    write_file(temporary_path, "[logging]\nlevel = warn\n");
    std::filesystem::rename(temporary_path, config_path);
    watcher.wait_for_change(2s);
    require(plane::core::current_log_level() == spdlog::level::warn, "原子替换未触发 warn 热更新");

    std::filesystem::remove(config_path);
    watcher.wait_for_change(2s);
    require(plane::core::current_log_level() == spdlog::level::warn, "删除配置文件不应改变当前日志级别");
    write_file(config_path, "[logging]\nlevel = info\n");
    watcher.wait_for_change(2s);
    require(plane::core::current_log_level() == spdlog::level::info, "配置文件恢复后未恢复热更新");

    if (geteuid() != 0) {
        write_file(config_path, "[logging]\nlevel = error\n");
        std::filesystem::permissions(config_path, std::filesystem::perms::none);
        watcher.wait_for_change(2s);
        require(plane::core::current_log_level() == spdlog::level::info, "配置文件不可读时不应改变当前日志级别");
        std::filesystem::permissions(config_path,
                                     std::filesystem::perms::owner_read | std::filesystem::perms::owner_write);
        watcher.wait_for_change(2s);
        require(plane::core::current_log_level() == spdlog::level::err, "配置文件恢复可读后未重新加载日志级别");
        write_file(config_path, "[logging]\nlevel = info\n");
        watcher.wait_for_change(2s);
    }

    watcher.stop();
    require(!watcher.active(), "日志级别监视器停止后仍处于活动状态");
    plane::core::LogLevelWatcher unavailable((directory / "missing/plane.ini").string());
    require(!unavailable.start() && !unavailable.active(), "配置目录不存在时不应启动监视器");
    unavailable.wait_for_change(1ms);
    plane::core::shutdown_logging();
}

}  // namespace

int main() {
    try {
        TemporaryDirectory directory;
        test_level_parse();
        test_level_config(directory.path / "level.ini");
        test_level_filter(directory.path / "filter-logs");
        test_watcher(directory.path / "watcher");
        return 0;
    } catch (const std::exception& error) {
        plane::core::shutdown_logging();
        std::fprintf(stderr, "动态日志级别测试失败: %s\n", error.what());
        return 1;
    }
}
